function test_presets
% Runs a short first case for every preset and checks seeded noise reproducibility.
% These are configuration smoke tests, not a full validation sweep of every case.
names={'smoke','angle','wheel','tuning','battery','payload','geometry','traction','current','timing','noise','initial_state','validation'};
for j=1:numel(names)
 c=lab_config(names{j});rows=lab_cases(c);[s,o]=lab_build(c,rows(1));
 s.duration=.1;
 if strcmp(c.gain_policy,'fixed'),o.K=lab_gain(rover_setup(false,c.motor,c.base));end
 r=digital_lqr_sim(false,[],[],s,o);assert(all(isfinite(r.X(:))));
 fprintf('Preset %s validated (%d planned cases).\n',names{j},numel(rows));
end
c=lab_config('noise');[s,o]=lab_build(c,struct('case_id',1,'noise_multiplier',1,'delay_s',.02));s.duration=.2;
rng(10);a=digital_lqr_sim(false,[],[],s,o);rng(10);b=digital_lqr_sim(false,[],[],s,o);
assert(isequaln(a.X,b.X)&&o.delay_samples==2,'Noise/delay reproducibility.');
fprintf('ALL PRESET CHECKS PASSED.\n');
end
