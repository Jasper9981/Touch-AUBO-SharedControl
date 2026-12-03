"""离线验证：原工程不变、真实模型、无障碍意图保持、绕障和策略部署一致性。"""
import json,hashlib,tempfile,sys,unittest
from pathlib import Path
import numpy as np
import torch
from environment import AuboEnv,ROOT
from sac import Actor,SAC
sys.path.insert(0,str(ROOT/'src/touch_aubo_shared/scripts'))
from master_model import MasterModel

class SharedTests(unittest.TestCase):
    def test_original_projects_unchanged(self):
        fixture=ROOT/'.original-hashes.json'
        if not fixture.exists():self.skipTest('Original machine workspace fixture is not distributed')
        hashes=json.loads(fixture.read_text())
        for path,digest in hashes.items():self.assertEqual(hashlib.sha256(Path(path).read_bytes()).hexdigest(),digest,path)
    def test_same_aubo_semantics(self):
        self.assertEqual((ROOT/'src/touch_aubo_shared/config/aubo_i5.srdf').read_bytes(),(ROOT.parent/'src/aubo_real_monitor/config/aubo_i5.srdf').read_bytes())
    def test_master_model_fk_drives_virtual_input_within_limits(self):
        model=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf')
        for x in np.linspace(0,-.16,30):
            actual=model.move(np.array([x,0,0]));np.testing.assert_allclose(actual,[x,0,0],atol=2e-5)
            for q,j in zip(model.q,model.joints):self.assertGreaterEqual(q,j[3]);self.assertLessEqual(q,j[4])
        np.testing.assert_allclose(model.fk(model.q)-model.anchor,actual)
    def test_no_obstacle_does_not_change_manual_command(self):
        with AuboEnv() as env:
            obs=env.reset(seed=12,scenario='none')
            for _ in range(100):
                self.assertEqual(env.baseline('rule',obs),-1)
                obs,_,done,_,info=env.step(-1)
                self.assertEqual(info['alpha'],0);self.assertAlmostEqual(info['correction'],0,places=10)
                self.assertFalse(info['blocked'])
                if done:break
    def test_arbitration_changes_path_not_just_stopping(self):
        outcomes={}
        for method in ['manual','rule']:
            with AuboEnv() as env:
                obs=env.reset(seed=42,scenario='single')
                for _ in range(400):
                    obs,_,done,truncated,info=env.step(env.baseline(method,obs))
                    if done or truncated:break
                outcomes[method]=info
        self.assertTrue(outcomes['manual']['blocked'])
        self.assertTrue(outcomes['rule']['success']);self.assertFalse(outcomes['rule']['blocked'])
        self.assertGreater(outcomes['rule']['min_tip_clearance'],0)
    def test_scenes_are_paired_and_actions_are_bounded(self):
        with AuboEnv() as env:
            env.reset(seed=123,scenario='unseen');objects=env.objects.copy();goal=env.goal.copy()
            env.reset(seed=123,scenario='unseen');np.testing.assert_array_equal(env.objects,objects);np.testing.assert_array_equal(env.goal,goal)
            for action in [-1,1,-1,1]:
                _,_,_,_,info=env.step(action);self.assertTrue(0<=info['alpha']<=1)
            with self.assertRaises(ValueError):env.step(float('nan'))
    def test_cpp_export_matches_pytorch(self):
        torch.manual_seed(3);actor=Actor()
        with tempfile.TemporaryDirectory() as directory,AuboEnv() as env:
            path=Path(directory)/'actor.txt';actor.export(path);env.load_actor(path)
            rng=np.random.default_rng(0)
            for _ in range(30):
                obs=rng.normal(size=44).astype(np.float32)
                with torch.no_grad():expected=actor(torch.from_numpy(obs)[None],True)[0].item()
                self.assertAlmostEqual(env.predict_actor(obs),expected,places=6)
    def test_sac_update_and_bad_model_fail_explicitly(self):
        agent=SAC(8,capacity=100)
        for _ in range(80):agent.add(np.ones(44),[0],1,np.ones(44),False)
        before=next(agent.actor.parameters()).detach().clone()
        result=agent.update(batch=16)
        self.assertTrue(all(np.isfinite(v) for v in result.values()))
        self.assertFalse(torch.equal(before,next(agent.actor.parameters()).detach()))
        with AuboEnv() as env:
            with self.assertRaises(RuntimeError):env.load_actor('/nonexistent/actor.txt')
if __name__=='__main__':unittest.main(verbosity=2)
