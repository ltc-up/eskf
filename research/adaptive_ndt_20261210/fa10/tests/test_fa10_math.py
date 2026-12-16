import unittest
import numpy as np

class FirstLidarAlgebraTest(unittest.TestCase):
    def test_gain_and_joseph_update_match_linear_kalman_equations(self):
        rng=np.random.default_rng(41)
        B=rng.normal(size=(15,15)); P=B@B.T+np.eye(15)
        H=rng.normal(size=(6,15)); C=rng.normal(size=(6,6)); R=C@C.T+np.eye(6)*0.25
        S=H@P@H.T+R; K=P@H.T@np.linalg.inv(S)
        np.testing.assert_allclose(K,P@H.T@np.linalg.solve(S,np.eye(6)),rtol=1e-12,atol=1e-12)
        A=np.eye(15)-K@H; Pj=A@P@A.T+K@R@K.T
        self.assertGreater(np.linalg.eigvalsh((Pj+Pj.T)/2).min(),0.)

    def test_map_b_translation_substitution_reduces_same_prior_innovation(self):
        # Frozen FA10 observation: MapB replaces a MapA residual without changing H/P/R.
        inn=np.array([-.2582759202,.2711818857,-.2373659458,0.,0.,0.])
        delta=np.array([.2508392334,-.2529830933,.0190563202])
        S=np.diag([1.2570990342,1.2590896390,6.9225415792,.251,.251,.251])
        alt=inn.copy(); alt[:3]+=delta
        self.assertLess(alt@np.linalg.solve(S,alt),inn@np.linalg.solve(S,inn))

if __name__=='__main__': unittest.main()
