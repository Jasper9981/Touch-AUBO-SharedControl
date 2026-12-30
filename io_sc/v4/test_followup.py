import unittest
import torch
import numpy as np
from agent import recovery_loss, cancellation, Train, FOLLOW
from task import STEP, episode, scene
from policy import Policy
from evaluate import MAIN, SHIFT, FIXED
import evaluate
from task import posterior

class Tests(unittest.TestCase):
    def test_motion(self):
        poses=STEP*np.array([[0,0],[1,0],[2,0],[1,0],[1,1],[1,1],[1,.5]])
        np.testing.assert_allclose(cancellation(poses),[0,0,1,1-np.sqrt(2)/2,0,0],atol=1.e-6)
    def test_hindsight_gradients(self):
        x=torch.zeros(2,38)
        # In the first transition, target 2 has command [0,1].
        x[0,28:30]=torch.tensor([0.,1.])
        x[1,24:26]=torch.tensor([-1.,0.])
        b=torch.eye(2).repeat(2,1,1)
        a=torch.zeros(2,2,requires_grad=True)
        true=torch.tensor([[2],[0]])
        w=torch.tensor([1.,0.])
        loss=recovery_loss(x,true,b,a,w)
        self.assertAlmostEqual(loss.item(),.25)
        loss.backward()
        torch.testing.assert_close(a.grad,torch.tensor([[0.,-.5],[0.,0.]]))
        a.grad.zero_()
        recovery_loss(x,true,b,a,w,True).backward()
        torch.testing.assert_close(a.grad,torch.tensor([[0.,-.25],[.25,0.]]))
    def test_same_initialization(self):
        bc=Policy()
        for name,base in FOLLOW.items():
            t=Train(name,1)
            s=scene(753)
            r=episode(bc,s,'straight',t.live)
            for a,b in zip(t.net.parameters(),Train(base,1).net.parameters()):
                torch.testing.assert_close(a,b)
            t.store(r,s.goal)
            self.assertEqual(t.cancels[0].item(),0)
            t.step()
            self.assertTrue(all(torch.isfinite(p).all() for p in t.net.parameters()))
    def test_panels(self):
        split=[MAIN,SHIFT,FIXED]
        ks=[k for group in split for _,k in group]+list(range(4500000,4500060))
        self.assertEqual(len(ks),len(set(ks)))
        self.assertTrue(all(k>4100000 for k in ks))
        for group in split:
            for u in set(v for v,k in group):
                self.assertEqual([sum(v==u and k%3==j for v,k in group) for j in range(3)],[20,20,20])

    def test_uniform_prior(self):
        for k in (12, 72, 31, 60012, 1100028, 4200317):
            s=scene(k)
            np.testing.assert_allclose(posterior(s.start,s.start,s.goals,0),np.full(3,1/3),atol=1e-9)

    def test_environment_only(self):
        bc=Policy()
        for baseline in ('oh','local'):
            a=Train(baseline,0)
            b=Train(baseline+'env',0)
            s=scene(65215)
            ep=episode(bc,s,'straight',a.live)
            a.store(ep,s.goal)
            b.store(ep,s.goal)
            for left, right in ((a.net,b.net),(a.value,b.value)):
                for x,y in zip(left.parameters(),right.parameters()):
                    torch.testing.assert_close(x,y,atol=0,rtol=0)
            x=a.data[:a.size].clone()
            y=b.data[:b.size]
            self.assertGreater(x[:,a.dim+3].abs().sum().item(),0.)
            x[:,a.dim+3]=0.
            torch.testing.assert_close(x,y,atol=0,rtol=0)
            torch.testing.assert_close(y[:,b.dim+2],torch.from_numpy(ep['env'])/10)
