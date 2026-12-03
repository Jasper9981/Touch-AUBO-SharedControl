"""SAC 动态权重学习：双 Q、tanh 高斯策略、自动温度和软更新。

学习的是人工/自主速度的融合比例，不是直接学习避障速度场。
动作 a∈[-1,1]，环境转换为自主权重 alpha=(a+1)/2。
依据 Haarnoja et al., https://arxiv.org/abs/1812.05905 。
"""
import copy

import numpy as np
import torch
from torch import nn
from torch.distributions import Normal

from environment import OBS_SIZE
from settings import SACSettings


def mlp(inputs, outputs):
    """两个隐层；Q 网络的输入为 [观测, 动作]。"""
    return nn.Sequential(
        nn.Linear(inputs, 64), nn.ReLU(),
        nn.Linear(64, 64), nn.ReLU(),
        nn.Linear(64, outputs),
    )


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.trunk = nn.Sequential(
            nn.Linear(OBS_SIZE, 64), nn.ReLU(),
            nn.Linear(64, 64), nn.ReLU(),
        )
        self.mu = nn.Linear(64, 1)
        self.log_std = nn.Linear(64, 1)

    def forward(self, obs, deterministic=False):
        hidden = self.trunk(obs)
        mean = self.mu(hidden)
        if deterministic:
            # 评估和在线部署采用均值动作，不额外加入探索噪声。
            return torch.tanh(mean), None
        std = self.log_std(hidden).clamp(-5, 2).exp()
        distribution = Normal(mean, std)
        latent = distribution.rsample()  # 重参数化，允许梯度经过动作传播。
        action = torch.tanh(latent)
        # tanh 改变概率密度，必须补 Jacobian 项。
        log_probability = (
            distribution.log_prob(latent) - torch.log(1 - action.square() + 1e-6)
        ).sum(-1, keepdim=True)
        return action, log_probability

    def export(self, path):
        """只导出确定性推理所需的 trunk + mu，供 Eigen C++ 推理器读取。"""
        with open(path, 'w') as stream:
            stream.write('TOUCH_SAC_V1 3\n')
            for layer in [self.trunk[0], self.trunk[2], self.mu]:
                weight = layer.weight.detach().cpu().numpy()
                bias = layer.bias.detach().cpu().numpy()
                stream.write(f'{weight.shape[0]} {weight.shape[1]}\n')
                np.savetxt(stream, weight, fmt='%.10g')
                np.savetxt(stream, bias[None, :], fmt='%.10g')


class SAC:
    def __init__(self, seed=0, capacity=None, settings=None):
        self.settings = settings or SACSettings()
        torch.manual_seed(seed)
        torch.set_num_threads(1)  # 每个训练种子单线程，便于同时运行多个独立种子。
        self.rng = np.random.default_rng(seed)
        self.actor = Actor()
        self.q1, self.q2 = mlp(OBS_SIZE + 1, 1), mlp(OBS_SIZE + 1, 1)
        self.t1, self.t2 = copy.deepcopy(self.q1), copy.deepcopy(self.q2)
        self.q_params = list(self.q1.parameters()) + list(self.q2.parameters())
        rate = self.settings.learning_rate
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=rate)
        self.q_opt = torch.optim.Adam(self.q_params, lr=rate)
        # 熵温度与共享控制自主权重是两个不同的量，不能混淆。
        self.log_temp = torch.tensor(
            self.settings.initial_log_temperature, requires_grad=True
        )
        self.temp_opt = torch.optim.Adam([self.log_temp], lr=rate)
        self.capacity = capacity or self.settings.replay_capacity
        self.ptr, self.size = 0, 0
        self.replay = [
            np.zeros((self.capacity, width), np.float32)
            for width in [OBS_SIZE, 1, 1, OBS_SIZE, 1]
        ]

    def act(self, obs, deterministic=False):
        with torch.no_grad():
            tensor = torch.as_tensor(obs, dtype=torch.float32)[None]
            return self.actor(tensor, deterministic)[0].numpy()[0]

    def add(self, obs, action, reward, next_obs, terminated):
        """超时不当作物理终止，Bellman 目标仍可 bootstrap。"""
        items = [obs, action, reward, next_obs, float(terminated)]
        for buffer, item in zip(self.replay, items):
            buffer[self.ptr] = item
        self.ptr = (self.ptr + 1) % self.capacity
        self.size = min(self.size + 1, self.capacity)

    def update(self, batch=None):
        batch = batch or self.settings.batch_size
        indices = self.rng.integers(self.size, size=batch)
        obs, action, reward, next_obs, done = [
            torch.as_tensor(buffer[indices]) for buffer in self.replay
        ]
        temperature = self.log_temp.exp().detach()
        with torch.no_grad():
            next_action, next_logp = self.actor(next_obs)
            next_input = torch.cat([next_obs, next_action], -1)
            soft_value = (
                torch.minimum(self.t1(next_input), self.t2(next_input))
                - temperature * next_logp
            )
            target = reward + self.settings.discount * (1 - done) * soft_value

        q_input = torch.cat([obs, action], -1)
        q_loss = (
            (self.q1(q_input) - target).square().mean()
            + (self.q2(q_input) - target).square().mean()
        )
        self.q_opt.zero_grad()
        q_loss.backward()
        self.q_opt.step()

        # 更新策略时保留 Q 对动作的导数，但不更新 Q 的参数。
        for parameter in self.q_params:
            parameter.requires_grad_(False)
        sampled_action, logp = self.actor(obs)
        policy_input = torch.cat([obs, sampled_action], -1)
        policy_loss = (
            temperature * logp
            - torch.minimum(self.q1(policy_input), self.q2(policy_input))
        ).mean()
        self.actor_opt.zero_grad()
        policy_loss.backward()
        self.actor_opt.step()
        for parameter in self.q_params:
            parameter.requires_grad_(True)

        temperature_loss = -(
            self.log_temp * (logp.detach() + self.settings.target_entropy)
        ).mean()
        self.temp_opt.zero_grad()
        temperature_loss.backward()
        self.temp_opt.step()
        with torch.no_grad():
            tau = self.settings.target_update
            for source, destination in [(self.q1, self.t1), (self.q2, self.t2)]:
                for parameter, target_parameter in zip(source.parameters(), destination.parameters()):
                    target_parameter.mul_(1 - tau).add_(parameter, alpha=tau)
        return {
            'q_loss': q_loss.item(), 'actor_loss': policy_loss.item(),
            'temperature': self.log_temp.exp().item(),
        }
