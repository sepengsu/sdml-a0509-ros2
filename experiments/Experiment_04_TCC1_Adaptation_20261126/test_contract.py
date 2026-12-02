import unittest
from common import *
import learn

class ContractTests(unittest.TestCase):
    def test_sampling_never_uses_validation_or_test(self):
        t=np.tile(np.arange(0,4,.01),12);ids=np.repeat(np.arange(1,13),400)
        d={'time':t,'trajectory':ids};a=learn.support_order(d,401);b=learn.support_order(d,401)
        np.testing.assert_array_equal(a,b);assert len(np.unique(a))==len(a)
        assert np.all(np.rint(t[a]*100).astype(int)%100==0)
        assert set(ids[a[:12]])==set(range(1,13))
    def test_history_is_causal_and_group_local(self):
        v=np.tile(np.arange(100)[:,None],(1,6));h=history(v,.1)
        np.testing.assert_allclose(h[:,:,0],v);np.testing.assert_allclose(h[25,:,20],v[5])
        assert np.all(h<=v[:,:,None])
    def test_physical_qr_preserves_objective_and_feasibility(self):
        rng=np.random.default_rng(5);Y=rng.normal(size=(80,6,10));psi=rng.normal(size=(80,6,2))
        theta=np.array([1.,.01,.01,0.,.02,0.,.03,0.,0.,.04]);a=rng.normal(size=(6,2));y=Y@theta+np.einsum('njk,jk->nj',psi,a)
        t,b,p=learn.physical(Y,psi,y)
        assert p['physical'] and p['qr_objective_relative_gap']<1e-7
        np.testing.assert_allclose(t,theta,atol=2e-5)
    def test_original_parameter_matched_architectures(self):
        assert learn.nparams(learn.branch('MLP'))==1806
        assert learn.nparams(learn.branch('KAN'))==1806
if __name__=='__main__':unittest.main()
