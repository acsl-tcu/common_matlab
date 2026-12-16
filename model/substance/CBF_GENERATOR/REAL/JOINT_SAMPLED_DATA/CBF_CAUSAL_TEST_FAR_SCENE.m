function objects=CBF_CAUSAL_TEST_FAR_SCENE()
% Test fixture only. No controller access to this scene before sensor hit.
% A cylinder in the straight route, beyond the initial 10 m sensor radius.
objects=obs_cylinder('causal_far',[0.2,16,2],1,4,[0,0,0]);
end
