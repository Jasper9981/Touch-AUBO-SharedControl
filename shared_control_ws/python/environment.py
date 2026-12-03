"""AUBO 原生运动学环境，不创建 ROS 节点/网络，也不使用真机驱动。"""
import ctypes as C
from pathlib import Path
import numpy as np
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/touch_aubo_shared/scripts'))
from master_model import MasterModel
from control_axes import master_to_task, task_to_master

ROOT = Path(__file__).resolve().parents[1]
OBS_SIZE = 44

class AuboEnv:
    def __init__(self, seed=0, scenario='train', horizon=400, ablation='none', native_library=None):
        self.rng = np.random.default_rng(seed)
        self.scenario, self.horizon, self.ablation = scenario, horizon, ablation
        self.lib = C.CDLL(str(native_library or ROOT/'devel/lib/libshared_env.so'))
        ptr, arr = C.c_void_p, C.POINTER(C.c_double)
        self.lib.sc_create.argtypes = [C.c_char_p, C.c_char_p]
        self.lib.sc_create.restype = ptr
        self.lib.sc_error.restype = C.c_char_p
        signatures = {'sc_reset':[ptr], 'sc_destroy':[ptr], 'sc_position':[ptr,arr],
                      'sc_target':[ptr,arr], 'sc_vectors':[ptr,arr], 'sc_obstacles':[ptr,arr,C.c_int],
                      'sc_observe':[ptr,arr], 'sc_step':[ptr,C.c_double,C.c_double,arr],
                      'sc_actor_load':[ptr,C.c_char_p], 'sc_actor_predict':[ptr,arr,arr]}
        for name, args in signatures.items():
            getattr(self.lib,name).argtypes=args
        self.lib.sc_destroy.restype=None
        self.handle=self.lib.sc_create(str(ROOT/'models/aubo_i5.urdf').encode(),
            str(ROOT/'src/touch_aubo_shared/config/aubo_i5.srdf').encode())
        if not self.handle: raise RuntimeError(self.lib.sc_error().decode())
        self.dt=.02

    def call(self, name, *args):
        if getattr(self.lib,name)(self.handle,*args) != 0:
            raise RuntimeError(self.lib.sc_error().decode())

    @staticmethod
    def pointer(x): return x.ctypes.data_as(C.POINTER(C.c_double))

    def position(self):
        x=np.zeros(3,dtype=np.float64);self.call('sc_position',self.pointer(x));return x

    def observation(self):
        x=np.zeros(OBS_SIZE,dtype=np.float64);self.call('sc_observe',self.pointer(x));return x.astype(np.float32)

    def set_target(self, target):
        self.target=np.ascontiguousarray(target,dtype=np.float64)
        self.call('sc_target',self.pointer(self.target))

    def reset(self, seed=None, scenario=None):
        """按种子重建场景；主端目标只依赖时间/种子，不依赖从臂表现。"""
        if seed is not None: self.rng=np.random.default_rng(seed)
        kind=scenario or self.scenario
        if kind=='train': kind=self.rng.choice(['none','single','multi'],p=[.25,.5,.25])
        if kind not in ['none','single','multi','unseen']:raise ValueError(kind)
        self.call('sc_reset');self.start=self.position()
        # 所有方法使用相同 seed 得到完全相同场景、目标及合成人工指令。
        direction=np.array([self.rng.uniform(-.3,.3),1.,self.rng.uniform(-.25,.25)])
        direction/=np.linalg.norm(direction)
        distance=self.rng.uniform(.20,.26)
        goal=self.start+direction*distance
        obstacles=[]
        if kind!='none':
            radius=self.rng.uniform(.025,.04) if kind!='unseen' else self.rng.uniform(.04,.055)
            center=self.start+direction*distance*.55
            center+=self.rng.normal(0,.006 if kind!='unseen' else .015,3)
            obstacles.append([*center,radius])
        if kind in ['multi','unseen']:
            count=2 if kind=='multi' else 4
            for i in range(count-1):
                offset=np.array([(-1 if i%2 else 1)*self.rng.uniform(.09,.13),self.rng.uniform(.15,.22),self.rng.uniform(-.05,.08)])
                obstacles.append([*(self.start+offset),self.rng.uniform(.02,.035)])
        self.objects=np.asarray(obstacles,dtype=np.float64).reshape(-1,4)
        # 排除初始碰撞；不会把碰撞起点当成失败样本污染比较。
        try:self.call('sc_obstacles',self.pointer(self.objects),len(self.objects))
        except RuntimeError:
            # 保留确定性，有限重试，不无限递归。
            for _ in range(20):
                self.objects[:,:3]+=np.array([0,0,.015])
                try:self.call('sc_obstacles',self.pointer(self.objects),len(self.objects));break
                except RuntimeError:pass
            else:raise RuntimeError('Cannot sample noncolliding scene')
        self.master=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf')
        # 与在线双模型仿真相同：目标经过主端 URDF 有界逆解及正运动学。
        delta=goal-self.start
        achieved=self.master.move(task_to_master(delta))
        goal=self.start+master_to_task(achieved)
        self.master=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf')
        self.goal=goal;self.set_target(self.start)
        self.steps=0;self.last_alpha=0.;self.previous_distance=float(np.linalg.norm(goal-self.start))
        self.path=0.;self.min_clearance=2.;self.correction=0.;self.weight_sum=0.;self.weight_change=0.
        self.tracking_squared=0.;self.acceleration_squared=0.;self.last_cart_velocity=np.zeros(3)
        self.last_position=self.start.copy();self.kind=kind
        return self.observation()

    def human_reference(self):
        # 与在线位置映射相同：逐渐移动的绝对目标，再经原生低通与 P 控制。
        t=(self.steps+1)*self.dt
        fraction=min(1.,t/1.4)
        ref=self.start+(self.goal-self.start)*fraction
        # 未见操作者指令：不同于训练的恒定直线路径。
        if self.kind=='unseen':ref+=np.array([.025*np.sin(3*t),0,.015*np.sin(2*t)])*min(1.,t)*max(0.,1-t/5)
        delta=ref-self.start
        achieved=self.master.move(task_to_master(delta))
        return self.start+master_to_task(achieved)

    def step(self, action, target=None):
        """动作[-1,1]转换成自主比例；返回观测、奖励、终止、超时和原始指标。"""
        value=float(np.asarray(action).reshape(-1)[0])
        if not np.isfinite(value):raise ValueError('Nonfinite action')
        wanted=(np.clip(value,-1,1)+1)/2
        self.set_target(self.human_reference() if target is None else target)
        stats=np.zeros(5);self.call('sc_step',wanted,self.dt,self.pointer(stats))
        self.steps+=1;position=self.position()
        distance=float(np.linalg.norm(position-self.goal));progress=self.previous_distance-distance
        clearance,alpha,correction,human_speed,blocked=stats
        success=distance<.015 and self.steps*self.dt>1.4
        reward=200*progress-.01-.08*correction/.8
        if self.ablation!='no_intent':reward-=.04*alpha*(clearance>.16)
        if self.ablation!='no_smooth':reward-=.05*(alpha-self.last_alpha)**2
        reward-=max(0.,.03-clearance)*2
        if blocked:reward-=20
        if success:reward+=20
        cart_velocity=(position-self.last_position)/self.dt
        self.acceleration_squared+=np.sum(((cart_velocity-self.last_cart_velocity)/self.dt)**2)
        self.last_cart_velocity=cart_velocity
        self.tracking_squared+=np.sum((position-self.target)**2)
        self.path+=np.linalg.norm(position-self.last_position);self.last_position=position
        self.min_clearance=min(self.min_clearance,clearance);self.correction+=correction*self.dt
        self.weight_sum+=alpha;self.weight_change+=abs(alpha-self.last_alpha)
        self.previous_distance=distance;self.last_alpha=alpha
        info={'success':bool(success),'blocked':bool(blocked),'error':distance,'tip_clearance':clearance,
              'alpha':alpha,'correction':correction,'path':self.path,'min_tip_clearance':self.min_clearance,
              'correction_integral':self.correction,'mean_alpha':self.weight_sum/self.steps,
              'weight_total_variation':self.weight_change,'time':self.steps*self.dt,
              'truncated':self.steps>=self.horizon,
              'tracking_rmse':float(np.sqrt(self.tracking_squared/self.steps)),
              'cartesian_acceleration_rms':float(np.sqrt(self.acceleration_squared/self.steps))}
        # 人工/自主/融合为最后一个 10 ms 子步的指令；actual 为整个 20 ms 步长的实际均速。
        vectors=np.zeros(12);self.call('sc_vectors',self.pointer(vectors))
        for i,name in enumerate(['human','auto','mixed','actual']):
            for axis,value in zip('xyz',vectors[3*i:3*i+3]):info[name+'_v'+axis]=float(value)
        return self.observation(),float(reward),bool(success or blocked),self.steps>=self.horizon,info

    def baseline(self, name, obs, fixed=.5):
        if name=='manual':return -1.
        if name=='fixed':return 2*fixed-1
        if name=='rule':
            # 由观测中的最近五个球形障碍推回间距，与 C++ guidance.risk 一致。
            risk=0.
            for i in range(5):
                j=19+5*i
                if obs[j+4]:
                    d=np.linalg.norm(obs[j:j+3]*.5)-obs[j+3]*.15-.025
                    relative=obs[j:j+3]*.5
                    if np.dot(obs[:3]*.8,-relative)>=0 and d>.035:continue
                    risk=max(risk,np.clip((.16-d)/.12,0,1))
            return 2*risk-1
        raise ValueError(name)

    def load_actor(self,path):self.call('sc_actor_load',str(path).encode())
    def predict_actor(self,obs):
        x=np.ascontiguousarray(obs,dtype=np.float64);out=np.zeros(1)
        self.call('sc_actor_predict',self.pointer(x),self.pointer(out));return out[0]*2-1
    def close(self):
        if self.handle:self.lib.sc_destroy(self.handle);self.handle=None
    def __enter__(self):return self
    def __exit__(self,*args):self.close()
