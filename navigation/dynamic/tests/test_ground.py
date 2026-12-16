"""Tests for surface separation, no ROS imports or robot access."""
from pathlib import Path
import unittest,sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"runtime"))
from ground_filter import classify

def floor(a=.108,b=.003,c=-.435):
    x,y=np.meshgrid(np.linspace(1.0,3.0,47),np.linspace(-1.1,1.1,33))
    z=a*x+b*y+c+np.random.default_rng(77).normal(scale=.002, size=x.shape)
    return np.column_stack((x.flatten(),y.flatten(),z.flatten())).astype('f4')

class TestGround(unittest.TestCase):
    def test_rig_tilt_and_obstacles(self):
        for angle in [(.108,.003,-.435),(.07,-.018,-.450),(.125,.02,-.422)]:
            f=floor(*angle)
            for h in [.025,.03,.05,.08,.30]:
                raised=f[100:230].copy()
                raised[:,2]+=h
                mask,e=classify(np.vstack((f,raised)))
                self.assertEqual(e["status"],"fit")
                self.assertLess(mask[:len(f)].mean(),.01)
                self.assertTrue(mask[len(f):].all())
    def test_sparse_degenerate_and_changed_mount(self):
        f=floor()
        for q in [f[:35],np.tile(f[:47],(7,1)),floor(c=-.29),floor(a=.28),floor(b=.2)]:
            self.assertTrue(classify(q)[0].all())
    def test_floor_only_never_hides_unobservable_scene(self):
        self.assertTrue(classify(floor())[0].all())
    def test_drop_and_outside(self):
        f=floor()
        extra=np.array([[4.12,0,.108*4.12-.435],[.7,2.4,.108*.7-.435],
                        [2.,.2,.108*2-.435-.08],[.5,0,.108*.5-.435]])
        mask,e=classify(np.vstack((f,extra)))
        self.assertEqual(e["status"],"fit")
        self.assertTrue(mask[-len(extra):].all())
    def test_ambiguous_surfaces(self):
        high=floor(c=-.405); ground=floor()
        both=np.vstack((high,ground))
        keep,_=classify(both)
        self.assertTrue(keep[:len(high)].all())
    def test_unusable_input(self):
        for p in [np.ones((2,4)),np.array([[1.,2.,np.nan]])]:
            with self.assertRaises(ValueError): classify(p)
    def test_no_mutation(self):
        p=np.vstack((floor(),[[.3,0,.3]]))
        copy=p.copy()
        mask,_=classify(p)
        self.assertTrue(np.array_equal(p,copy))
        self.assertTrue(np.array_equal(mask,classify(copy)[0]))

if __name__=="__main__":unittest.main(verbosity=2)
