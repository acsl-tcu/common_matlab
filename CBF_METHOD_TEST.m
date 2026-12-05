function report=CBF_METHOD_TEST(H,runLegacy,suite)
% REV052 independent method research, not a commonization patch.
% Place at common_matlab root. Run CBF_METHOD_TEST. Only result ZIP remains.
% No INIT, DISPATCH, generated files, HLC or trajectory changes.
if nargin<1||isempty(H),H=.025;end
if nargin<2||isempty(runLegacy),runLegacy=true;end
if nargin<3||isempty(suite),suite='REV052';end
assert(any(strcmp(suite,{'REV048','REV049','REV048_049','REV050','REV051','REV052'})),'CBFMethod:Suite','Suite must be REV048, REV049, REV048_049, REV050, REV051 or REV052');
validateattributes(H,{'numeric'},{'real','scalar','finite','positive'});
validateattributes(runLegacy,{'logical','numeric'},{'scalar','real','finite'});
assert(H<=.1,'CBFMethod:Period','Research period must be <= 0.1 s');
root=fileparts(mfilename('fullpath')); proj=root;
if ~isfolder(fullfile(proj,'model','substance','CBF_GENERATOR')),proj=fullfile(root,'project');end
g=fullfile(proj,'model','substance','CBF_GENERATOR');
assert(isfolder(g),'CBFMethod:Root','Place this file at common_matlab root');
oldpath=path;oldrng=rng;oldpwd=pwd;work=tempname;mkdir(work);
cleanup=onCleanup(@()finish(work,oldpath,oldrng,oldpwd)); %#ok<NASGU>
addpath(fullfile(g,'COMMON'),fullfile(g,'REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED'),'-begin');
assert(strcmp(which('CBF_COMMON_MODEL'),fullfile(g,'COMMON','CBF_COMMON_MODEL.m')),'CBFMethod:ModelPath');
assert(strcmp(which('CBF_REAL_D2T_JET'),fullfile(g,'REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED','CBF_REAL_D2T_JET.m')),'CBFMethod:JetPath');
rng(20261201,'twister');P=struct('m',.762,'mL',.14,'cableL',2,'gravity',9.81,'J',[.02237568;.02985236;.0480374],'dstx',0,'dsty',0);
Hlegacy=.025; % Frozen historical regression benchmark, not the new controller period.
rows=cell(0,5); data=struct; logs={};
tests={ 'geometry','REV010 shifted and COM vs directional COM',@()geometry_test(P,Hlegacy); ...
 'ct_joint','CT COM rows and whole-input-box feasibility',@()ct_test(P,Hlegacy); ...
 'ct_shift','Fixed-plane shifted ellipsoid and cable fourth-order jets',@()shift_jet_test(P); ...
 'tube','REV010 ZOH tube vs independent ODE; mutation tests',@()tube_test(P,Hlegacy); ...
 'dt_active','Real ZOH input optimization and active constraints',@()dt_active_test(P,Hlegacy); ...
 'coordinate','R1 / tension / flatness consistency',@()coordinate_test(P); ...
 'iccbf','Raw-input ICCBF b2 and kink counterexample',@()iccbf_test(P); ...
 'backstepping','ROM authority / DRD and rectification blockers',@()rom_test(P); ...
 'invariant','R5 sampled nonlinear hover terminal set',@()invariant_test(P,Hlegacy); ...
 'prediction','Multi-step tube with distinct held inputs',@()prediction_test(P,Hlegacy); ...
 'physical_impossibility','All-input collision bound for original load approach case',@()physical_impossibility_test(P,Hlegacy); ...
 'dt_fast','Full-box QP candidate search with final tube check',@()dt_fast_test(P,Hlegacy); ...
 'ct_full','Shift/COM all geometry, angle, tension and polynomial hold',@()ct_full_test(P,Hlegacy); ...
 'ic_smooth','Smoothed ICCBF through b3 and joint raw-input rows',@()ic_smooth_test(P,Hlegacy); ...
 'backstep_com','Exact fourth-order COM Safe Backstepping',@()backstep_com_test(P,Hlegacy); ...
 'rom_tracking','ROM tracking and rectified intermediate-stage prototypes',@()rom_tracking_test(P,Hlegacy); ...
 'flat_tension','Sixth-order flatness reconstruction and tension consistency',@()flat_tension_test(P); ...
 'invariant_improved','Tighter blockwise local invariant set',@()invariant_improved_test(P,Hlegacy); ...
 'backup_terminal','Multi-step local terminal containment',@()backup_terminal_test(P,Hlegacy); ...
 'local_filter','Certified local invariant-set input QP over 4 periods',@()local_filter_test(P,Hlegacy); ...
 'dt_period_sweep','Native discrete interval and decay across sampling periods',@()dt_period_sweep_test(P); ...
 'dt_grazing','Exact intersample collision with safe endpoints',@()dt_grazing_test(P); ...
 'dt_predecessor','Finite-step predecessor of translated terminal family',@()dt_predecessor_test(P); ...
 'dt_invariant_period','Rebuild terminal certificates for each period and mass',@()dt_invariant_period_test(P); ...
 'dt_input_authority','Exact ZOH linearization and small-H input authority',@()dt_input_authority_test(P); ...
 'all_methods_joint','Same state, obstacles, full constraint joint optimization',@()all_methods_joint16(P); ...
 'dt_geometry_joint','Native discrete geometry variants with all constraints',@()dt_geometry_joint16(P); ...
 'rom_smooth_identity','Activated ROM exact tracking identity',@()rom_smooth_identity16(P); ...
 'dt_vertical_kernel','Exact sampled vertical stopping-set benchmark',@()dt_vertical_kernel16(P); ...
 'flat_candidate_joint','Flatness/tension reconstructed input sequence with all physical constraints',@()flat_candidate_joint16(P); ...
 'recursive_certificate','Retained certified suffix and terminal invariance, full constraints',@()recursive_certificate17(P); ...
 'ct_stage_interval','Fixed-plane HOCBF stage enclosure over held quadratic thrust',@()ct_stage_interval18(P); ...
 'ground_recovery','Exact vertical ground-recovery witness under ZOH',@()ground_recovery18(P); ...
 'forward_plan','Forward-selected 3-D finite-horizon plan proposals and certification',@()forward_plan18(P); ...
 'ct_stage_diagnostic','Separate sampled stage violation and enclosure conservatism',@()ct_stage_diagnostic19(P); ...
 'dt_taylor_tube','Higher order validated flow enclosure and terminal tests',@()dt_taylor_test19(P); ...
 'ct_cached_rows','Cached generated jets and full joint point-QP benchmark',@()ct_cached_test20(P); ...
 'dt_rt_certificate','Offline robust suffix tube and online certified joint input selection',@()dt_rt_test20(P); ...
 'energy_barrier','Exact-model mechanical energy containment and boundary counterexample',@()energy_barrier21(P); ...
 'sd_vertex_rows','Nonpredictive full-box sampled-data vertex row certificate',@()sd_vertex_rows21(P); ...
 'local_soc','Nonpredictive local invariant-state SOCP vs triangle QP',@()local_soc21(P); ...
 'sd_partition','Full-domain subcell sampled-data certificate diagnostic',@()sd_partition22(P); ...
 'local_metric','Offline fixed metric and feedback invariant-set redesign',@()local_metric22(P); ...
 'sd_tight_qp','Nonpredictive candidate-specific stage tightening over full physical box',@()sd_tight_qp23(P,H); ...
 'local_union','Nonpredictive translated invariant-set union with local SOCP',@()local_union23(P,H); ...
 'thrust_chain','Production thrust input kernel and exact held-input chain',@()thrust_chain24(P,H); ...
 'sd_integrated','Integrated one-hold lower-stage bound, physical thrust kernel, carried state',@()sd_integrated24(P,H); ...
 'dt_motion_barrier','Position-free reduced-state contraction and clearance budget SOCP',@()dt_motion_barrier24(P,H); ...
 'plane_pose','Rotated ellipsoid support plane and trajectory geometry stress',@()plane_pose25(P,H); ...
 'trajectory_joint','Closed-loop trajectory, obstacle orientation and all-constraint stress',@()trajectory_joint25(P,H); ...
 'trajectory_method_screen','All CT prototype trajectory/pose point-feasibility screen',@()traj_method_screen25(P,H); ...
 'body_guard','Analytic ZOH angular momentum body invariant set',@()body_guard_test26(P,H); ...
 'active_trajectory','Active collision-route and angular recovery comparative stress',@()trajectory_active26(P,H); ...
 'late_authority','All-input late approach impossibility and closest-plane nominal witness',@()late_authority27(P,H); ...
 'affine_trajectory','Nonpredictive exact nonlinear affine-stage rows and closest-plane trajectory comparison',@()affine_trajectory27(P,H); ...
 'vertical_active','Nonpredictive exact vertical stopping-set input projection on active references',@()vertical_active27(P,H); ...
 'affine_replay','Same rejected candidates, second-order directional enclosure and full-box thrust diagnosis',@()affine_replay28(P); ...
 'affine_repair','Closed-loop directional enclosure and physical acceleration metric comparison',@()affine_repair28(P,H); ...
 'direct_zoh_rows','Exact affine-in-input second time derivative and full-box one-hold certificate',@()direct_zoh_rows29(P); ...
 'direct_zoh_trajectory','Direct discrete-stage QP versus point QP on active trajectories',@()direct_zoh_trajectory29(P,H); ...
 'joint_energy_boundary','Exact cable-energy outward boundary despite positive body and tension margins',@()joint_energy_boundary29(P,H); ...
 'joint_viability_replay','Logged failure replay: joint point reserve and robust next-point witness',@()joint_viability_replay30(P); ...
 'buffered_trajectory','Joint point and absolute stage buffer with signed energy enclosure',@()buffered_trajectory30(P,H); ...
 'cable_authority','Necessary all-input cable energy viability bound',@()cable_authority30(P,H); ...
 'plane_support_replay','Stage/nominal-aware support planes on actual REV030 snapshots',@()plane_support_replay31(P); ...
 'plane_trajectory','Five fixed normal policies, joint safety on active trajectories',@()plane_trajectory31(P,H); ...
 'moving_kernel','Constructive translating joint invariant family',@()moving_kernel32(P,H); ...
 'rotating_orbit','Exact nonhover rotating invariant orbits',@()rotating_orbit32(P,H); ...
 'kernel_coverage','Actual REV031 states and invariant-family coverage',@()kernel_coverage32(P,H); ...
 'orbit_neighborhood','Full physical chart rotating invariant neighborhood',@()orbit_neighborhood32(P,H); ...
 'orbit_block','Blockwise exact-model invariant neighborhood',@()orbit_block_test33(P,H); ...
 'orbit_predecessor','Analytic directional predecessor union',@()orbit_pre_test33(P,H); ...
 'translating_coverage','Logged state membership of expanded full chart family',@()translating_coverage33(P,H); ...
 'orbit_layers','Robust multi-step directional predecessor layers',@()orbit_layers34(P,H); ...
 'layer_coverage','Actual flight state coverage and optimized ray support',@()layer_coverage34(P,H); ...
 'logged_capture','Offline certified state-ball capture graph from actual snapshots',@()logged_capture34(P,H); ...
 'signed_map','Interval Jacobian and signed variational map audit',@()signed_map35(P,H); ...
 'feedback_funnel','Robust state-feedback capture ellipsoid transitions',@()feedback_funnel35(P,H); ...
 'finite_core','Nonpredictive finite-step full-chart invariant union',@()finite_core_test36(P,H); ...
 'signed_filter','Signed endpoint filter and finite-step terminal capture',@()signed_filter_test36(P,H); ...
 'shape_review','Physical shape support and current ID3 coverage audit',@()shape_review38(P); ...
 'joint_redesign','Matched CT and DT full constraints and dual diagnostics',@()joint_redesign38(P,H); ...
 'swing_invariant','Exact nonzero swing invariant family for both hold profiles',@()swing_invariant38(P,H); ...
 'boundary_review','Pure physical boundary counterexamples in original model',@()boundary_review38(P); ...
 'solver_audit','Positive LP margin vs scaled active-set QP',@()solver_audit39(P,H); ...
 'coupled_brake','Exact CT and DT coupled cone energy and COM braking',@()coupled_brake39(P,H); ...
 'body_momentum','CT body stopping and DT signed angular momentum bound',@()body_momentum39(P,H); ...
 'late_bound','Exact all-input late-load clearance upper bound',@()late_bound39(P,H); ...
 'com_energy','Exact COM energy identity and nonlinear remainder audit',@()com_energy40(P,H); ...
 'com_invariant','CT/DT RAW/D2T directional joint invariant motion certificate',@()com_invariant40(P,H); ...
 'com_coverage','Period/mass and physical speed slice coverage',@()com_coverage40(P,H); ...
 'com_joint_boundary','Exact joint cable energy / load ground boundary conflict',@()com_joint_boundary40(P,H); ...
 'signed_ground','REV040 boundary replay with directional pure-angle recovery and COM bridge',@()signed_ground41(P,H); ...
 'directional_kernel','Exact fixed-axis CT/DT joint directional braking with angular momentum',@()directional_kernel41(P,H); ...
 'directional_rows','Full-box general CT point and DT directional stopping rows',@()directional_rows41(P,H); ...
 'flat_stop','Variable-attitude CT braking interval certificate at practical speeds',@()flat_stop41(P,H); ...
 'dt_integrated_rows','Integrated cubic and compact monotone DT rows',@()integrated_rows42(P,H); ...
 'dt_input_remainder','Input-box dependent jerk, RAW and D2T polynomial hold comparison',@()dt_input_remainder42(P,H); ...
 'ct_boundary','CT zero-rate degeneracy and exact tangency audit',@()ct_boundary42(P,H); ...
 'flat_stop_refine','CT flat braking interval refinement',@()flat_stop_refine42(P,H); ...
 'flat_stop_hold','Actual RAW and D2T held-model braking replay',@()flat_stop_hold42(P,H); ...
 'braking_invariant','Offline robust sampled braking funnel attempt',@()braking_invariant42(P,H); ...
 'qp_feasible_repair','Strict feasible QP segment repair on full box',@()qp_feasible_repair43(P,H); ...
 'directional_authority','Exact RAW and D2T directional acceleration authority',@()directional_authority43(P,H); ...
 'stopping_distance','All-input necessary gap vs CT sufficient stopping witness',@()stopping_distance43(P,H); ...
 'body_cable_joint','Variable-axis joint CT/DT RAW/D2T invariant kernel',@()body_cable_joint43(P,H); ...
 'dt_recursive','Repeated one-hold safety and next-row feasibility audit',@()dt_recursive43(P,H); ...
 'funnel_expansion','Exact translation-symmetry invariant funnel union',@()funnel_expansion43(P,H); ...
 'd2t_authority','Exact horizontal load leading input authority order',@()d2t_authority43(P,H); ...
 'recursive_failure_audit','Row-specific full-box and exact-input certificate diagnostics',@()recursive_failure_audit44(P,H); ...
 'signed_joint_kernel','Exact vertical modal signed joint CT/DT RAW/D2T kernel',@()signed_joint_kernel44(P,H); ...
 'common_policy_barrier','Exact 3D COM modal CT and nonlinear held D2T proof',@()common_policy_barrier44(P,H); ...
 'fixed_environment_sweep','Fixed opposing planes, speed and swing coverage',@()fixed_environment_sweep44(P,H); ...
 'discrete_predecessor','Actual held-input candidate gate into proven modal kernel',@()discrete_predecessor44(P,H); ...
 'stopping_bound_refine','Same-state all-input lower bound and modal upper bound',@()stopping_bound_refine44(P,H); ...
 'runtime_audit','Warm/cold arithmetic policy and certification runtime',@()runtime_audit44(P,H); ...
 'ct_shared_rows','Nonsmooth CT common-invariant-set joint affine rows and QP',@()ct_shared_rows44(P,H); ...
 'adaptive_geometry','State-dependent cable support in common modal kernel',@()adaptive_geometry45(P,H); ...
 'direct_flat_kernel','Direct load CT lifted invariant family',@()direct_flat_kernel45(P,H); ...
 'partwise_candidates','Direct HOCBF, backstep, signed energy, rectification and cone CT/DT audit',@()partwise_candidates45(P,H); ...
 'vertical_joint','Exact vertical restricted common invariant benchmarks for all methods',@()vertical_joint45(P,H); ...
 'flat_held_gate','Direct-load CT versus actual held-input mismatch and proven DT gate',@()flat_held_gate45(P,H); ...
 'direct_authority','Noncollocated force inverse and actual decoupling ranks',@()direct_authority45(P,H); ...
 'direct_state_inverse','Exact direct load physical-state lift and all-time joint subset',@()direct_state_inverse46(P,H); ...
 'mixed_relative_degree','Exact gamma and cable tangent input inverse',@()mixed_relative_degree46(P,H); ...
 'cascade_backstepping','D2T high-order HOCBF / strict feedback / rectified rows',@()cascade_backstepping46(P,H); ...
 'direct_dt_kernel','Certified predecessor into proven DT terminal kernel',@()direct_dt_kernel46(P,H); ...
 'cone_zero_velocity','Exact finite-stop cone alternative on vertical manifold',@()cone_zero_velocity46(P,H); ...
 'joint_compatibility','Analytic high-order candidate boundary exclusion',@()joint_compatibility46(P,H); ...
 'direct_modal_opt','Rate and lift selection with correlated all-time joint certificate',@()direct_modal_opt47(P,H); ...
 'swept_geometry','True sphere and swept whole-body cable clearance',@()swept_geometry47(P,H); ...
 'direct_sampled_kernel','Independent full physical chart CT/DT RAW/D2T invariant kernel',@()direct_sampled_kernel47(P,H); ...
 'direct_predecessor','Direct chart held-input predecessor certificate',@()direct_predecessor47(P,H); ...
 'equilibrium_barrier','Dimensionless equilibrium backstepping and actual input rows',@()equilibrium_barrier47(P,H); ...
 'high_order_boundary','Explicit fourth-order HOCBF and Rectified boundary counterexamples',@()high_order_boundary47(P,H); ...
 'held_braking_capture','Fixed scene practical speed RAW sampled feedback funnel',@()held_braking_capture47(P,H); ...
 'swept_avoidance','Non-stopping direct CT route and whole-system swept certificate',@()swept_avoidance48(P,H); ...
 'moving_terminal_kernel','Moving terminal CT/DT RAW/D2T core',@()moving_terminal_kernel48(P,H); ...
 'ct_avoidance_filter','Finite CT tracking tube and nominal input freedom',@()ct_avoidance_filter48(P,H); ...
 'dt_avoidance_filter','Native RAW/D2T non-stopping sampled funnel',@()dt_avoidance_filter48(P,H); ...
 'avoidance_bank','Fixed close/multiple/curved scenes, transverse bank and exact CT whole-part proof',@()avoidance_bank49(P,H); ...
 'ct_affine_filter','Full certified reference input box and exact affine CT barrier projection',@()ct_affine_filter49(P,H); ...
 'dt_signed_filter','Signed endpoint convex gate in moving terminal benchmark',@()dt_signed_filter49(P,H); ...
 'dt_avoidance_bank','Selected close route with actual RAW/D2T held funnel and signed filter',@()dt_avoidance_bank49(P,H); ...
 'free_state_kernel','Reference-free joint ray kernel and nominal held-input gate',@()free_state_kernel50(P,H); ...
 'vertical_viability','Analytic CT viability kernel vs DT sufficient stopping subset',@()vertical_viability50(P,H); ...
 'translated_avoidance','Galilean lift of certified non-stopping avoidance families',@()translated_avoidance50(P,H); ...
 'viability_boundary','Exact vertical CT/DT maximal kernel and complete scalar safe-action interval',@()viability_boundary51(P,H); ...
 'internal_motion_domain','Non-contracting oscillatory cable invariant terminal',@()internal_motion_domain51(P,H); ...
 'head_on_viability','State-based nonstopping upright avoidance predecessor union',@()head_on_viability51(P,H); ...
 'safe_action_domain','Full scalar input range prefix and certified suffix',@()safe_action_domain51(P,H); ...
 'predecessor_expansion','Full physical state multi-hold certified predecessor',@()predecessor_expansion51(P,H); ...
 'recursive_joint_filter','Nominal prefix acceptance and retained certified suffix to obstacle passage',@()recursive_joint_filter51(P,H); ...
 'directional_cable_energy','Exact transverse swing plane and directional geometry',@()directional_cable_energy52(P,H); ...
 'tilted_energy_domain','Tilted angular momentum and relative energy joint invariant core',@()tilted_energy_domain52(P,H); ...
 'joint_action_polytope','Convex certified DT action hull and CT boundary gate',@()joint_action_polytope52(P,H); ...
 'active_nominal_filter','Full torque/thrust active sampled filter, fixed scene',@()active_nominal_filter52(P,H); ...
 'yaw_fixed_audit','Exact yaw-zero principal-axis submanifold and general restriction audit',@()yaw_fixed_audit52(P,H); ...
 'planar_side_pass','Non-stopping side passage with exact forward symmetry',@()planar_side_pass52(P,H)};
if ~runLegacy
 switch suite
 case 'REV048',tests=tests(end-22:end-19,:);
 case 'REV048_049',tests=tests(end-22:end-15,:);
 case 'REV049',tests=tests(end-18:end-15,:);
 case 'REV050',tests=tests(end-14:end-12,:);
 case 'REV051',tests=tests(end-11:end-6,:);
 otherwise,tests=tests(end-5:end,:);
 end
end
for k=1:size(tests,1)
 t=tic;name=tests{k,1};try
  d=tests{k,3}();data.(name)=d;status='PASS_CHECK';if ~d.passed,status='FAIL_CHECK';end
  rows(end+1,:)={name,tests{k,2},status,1000*toc(t),d.scope}; %#ok<AGROW>
  fprintf('%s %s\n',name,status);
 catch ME
  logs{end+1}=getReport(ME,'extended','hyperlinks','off'); %#ok<AGROW>
  rows(end+1,:)={name,tests{k,2},'ERROR',1000*toc(t),ME.message}; %#ok<AGROW>
  fprintf('%s ERROR: %s\n',name,ME.message);
 end
end
summary=cell2table(rows,'VariableNames',{'Method','Test','Status','Ms','Scope'});
report=struct('revision','REV052','suite',suite,'summary',summary,'data',data,'P',P,'dt',H,'legacyDt',Hlegacy,'runLegacy',logical(runLegacy),'matlab',version,'globalSafetyCertified',false);
for nm=fieldnames(data)'
 a=data.(nm{1});if isfield(a,'cases'),writetable(a.cases,fullfile(work,[nm{1} '.csv']));end
 if isfield(a,'planCases'),writetable(a.planCases,fullfile(work,[nm{1} '_plans.csv']));end
 if isfield(a,'audit'),writetable(a.audit,fullfile(work,[nm{1} '_audit.csv']));end
end
writetable(summary,fullfile(work,'summary.csv'));save(fullfile(work,'report.mat'),'report','-v7');
fid=fopen(fullfile(work,'errors.txt'),'w');assert(fid>=0);for k=1:numel(logs),fprintf(fid,'%s\n\n',logs{k});end;fclose(fid);
fid=fopen(fullfile(work,'README.txt'),'w');fprintf(fid,['REV052. PASS_CHECK means only the named check passed, including expected counterexamples.\n' ...
 'REV011 tests retained. New tests cover joint continuous rows, polynomial thrust interval tube, smooth ICCBF, COM backstepping/ROM/rectified, flatness, improved invariant set, faster DT candidate search and local invariant QP.\n' ...
 'Read each Scope and the detailed CSV: LP feasibility, initial-set membership, interval certificate and recursive guarantee are different.\n' ...
 'No global safety claim. R5/local filter are conditional local exact-model real-arithmetic results. Numerical margins are not directed rounding.\n' ...
 'No production INIT, generators, HLC or trajectory modifications. DRD/Rectified prototypes are COM-specific inspired constructions, not proof of original theorem on raw load geometry.\n' ...
 'All inputs are actual held controls or explicit quadratic thrust profiles; no assumption of constant input across multiple periods.\n' ...
 'REV015 adds native discrete period sweep, grazing counterexample, translated terminal predecessor witnesses, period-dependent invariant certificate and discrete input authority.\n' ...
 'REV016: common all-constraint cases, native discrete geometry variants, activated ROM, ICCBF fixed gain study and exact vertical stopping benchmark, flatness-derived held input sequences. No new global certificate.\n' ...
 'REV017 fixes REV016 endend parse error, uses evaluator planes for ODE comparisons, adds conditional retained suffix + terminal proof witness. No global certificate.\n' ...
 'REV018 adds interval Taylor Lie-stage verification (not directed rounding), exact vertical ground witness and forward finite-horizon plan proposals. No global or recursive claim from a one-step certificate.\n' ...
 'REV019: fixed-candidate CT stage diagnostics and fourth-order Taylor ZOH endpoint enclosure with block comparison flow. Real arithmetic, not directed rounding. No production changes.\n' ...
 'REV020: cached CT jets (same point rows, no new CT proof); offline robust suffix certificate with online arithmetic input selection, context/state checks, timing split and terminal feedback. Exact model/static environment/real arithmetic. Not a production controller or WCET proof.\n' ...
 'REV021: energy boundary counterexample, full-box SD affine stage vertex lower bounds, direct nonpredictive local invariant SOCP. No global guarantee. coneprog required for local_soc.\n' ...
 'REV022: full-domain subcell SD diagnosis, separately timed point candidate certificate; offline invariant feedback/metric redesign and exact-model sampled ODE checks. No global claim. Cell scan is NOT an online controller.\n' ...
 'REV023: new tests use configurable H (default 25ms); legacy fixed-period regression tests retain their historical sampling conditions. Optional second argument false runs only the two new tests.\n' ...
 'REV024: compare strict final-stage vs integrated lower-stage sufficient conditions, production thrust stopping kernel, nonzero thrust rate and consecutive holds; no full recursive feasibility claim. Position-free motion barrier with sampled contraction and clearance budget. Optional false runs REV024 three tests.\n' ...
 'REV025: oriented static ellipsoid support candidates and multi-trajectory closed-loop research controller stress. Optional false runs REV025 three tests. Not HLC, not a recursive certificate.\n' ...
 'REV026: body-only analytical ZOH guard and intentionally active trajectories. Optional false runs new two tests. ICCBF point proposal plus physical interval, not full ICCBF stage proof.\n' ...
 'REV027: exact-model late approach displacement bound; closest support candidates; fixed affine-stage design with exact nonlinear point rows and physical plus stage interval checks. Optional false runs three REV027 tests. Joint 3-D recursion not proved; vertical stopping-set recursion only.\n' ...
 'REV028: replay actual REV027 rejected states and held inputs at recorded 25ms; directional second-order enclosure and kinetic acceleration metric, new closed-loop runs at configurable H. No joint recursive proof. Optional false runs two new tests.\n' ...
 'REV029: exact affine second derivative under raw ZOH, Bernstein direct stage QP, full-domain uniform remainder diagnostic and exact logged REV028 stop replays. Conditional one-hold certificate only; exact cable-energy boundary counterexample. Optional false runs three new tests.\n' ...
 'REV030: buffered joint point/direct proposals, signed energy-rate enclosure, robust terminal point LP offline only and all-input cable energy exclusion. Not a joint recursive proof. Optional false runs three new tests.\n' ...
 'REV031: support plane stage/control-aware finite bank, safe normal renewal, common/per-part comparison, offline SOCP benchmark and real-arithmetic upper bound. Optional false runs two new tests. No recursive or WCET guarantee.\n' ...
 'REV032: translating invariant families via exact velocity symmetry, exact circular invariant orbits, logged-state membership coverage. Full 16D rotating neighborhood certificate. Optional false runs four new tests. Not a general joint viability kernel, no directed rounding or WCET.\n' ...
 'REV033: blockwise nonlinear remainder and padded variation-of-constants integral; expanded orbit neighborhoods, analytic one-step predecessor union, translating coverage. Optional false runs three new tests. No generic full-state viability guarantee.\n' ...
 'REV034: cached robust multi-step predecessor layers, same feedback with certified nominal input correction, offline ray-plane SOCP coverage, and actual logged-state capture graph. Optional false runs three new tests. No general recovery or WCET proof.\n' ...
 'REV035: signed interval variational maps with full 19-state ambient error and robust feedback ellipsoid transitions into the 16-state physical core. Optional false runs two new tests. No global certificate, no directed rounding or WCET.\n' ...
 'REV036: finite-step Minkowski-sum invariant union with same held state feedback, direct signed point endpoint certificate, expanded terminal capture. Optional false runs two new tests. No general joint viability kernel or WCET guarantee.\n' ...
 'REV038: matched physical shape and constraint review, independent CT/DT rows, exact nonzero swing invariant family. Optional false runs four new tests. No general joint invariance or WCET proof.\n' ...
 'REV039: full-box scaled QP diagnosis, exact tilted-axis cone/COM braking CT and DT, body momentum stop, all-input late clearance bound. Optional false runs four new tests. No general 3D joint proof or WCET.\n' ...
 'REV040: exact COM energy identity, directional rest-point joint invariant family (CT/DT RAW/D2T), physical speed/period/mass coverage, exact joint ground/energy boundary conflict. Optional false runs four new tests. Local sufficient input family only; no global guarantee or WCET.\n' ...
 'REV041: signed pure-angle boundary replay, exact fixed-axis directional joint CT/DT kernel with cable angular momentum, full-box general RAW directional stop point/one-hold rows, continuous variable-attitude flat braking interval certificate. Optional false runs four REV041 tests. No general 3D joint recursion or D2T extension; no WCET.\n' ...
 'REV042: six new tests, integrated/compact rows, input-dependent bounds and RAW/D2T comparison, CT boundary, refined CT flat stop, held-model replay and robust DT RAW funnel attempt. No general joint proof. Optional false runs six REV042 tests.\n' ...
 'REV043: seven new tests, strict row repair, exact directional authority and all-input necessary plane gap, variable-axis joint CT/DT RAW/D2T certificate, repeated one-hold audit, translated funnel union, high-order input authority. Optional false runs seven new tests. No global certificate or WCET.\n' ...
 'REV044: signed vertical modal joint kernel, 3-D CT exact COM linearization and DT nonlinear remainder proof, fixed scene sweep, per-row failure audit, one-step candidate gate and timing. Optional false runs eight new checks including CT shared affine rows. No global guarantee, no directed rounding or WCET.\n' ...
 'REV045: six tests, adaptive cable support in REV044 kernel, direct CT load lifted family, per-part CT/DT candidates and full-box dual, exact vertical joint benchmarks, CT versus held gate. Optional false runs six REV045 tests. No general 3D invariance or WCET.\n' ...
 'REV046: physical-state direct CT lift, mixed relative degree authority, exact high-order candidate rows, DT predecessor to inherited kernel, finite-stop cone and boundary counterexample. Optional false runs six REV046 tests. No general 3D joint QP certificate.\n' ...
 'REV047: seven new checks: correlated CT direct lift and rate bank, swept true spheres, independent local physical-chart CT/DT RAW/D2T, predecessor, equilibrium backstep, high-order boundary counterexamples and fixed-scene RAW capture. No general safety or WCET.\n' ...
 'REV048: four new tests, non-stopping CT swept avoidance/rejoin, moving core, robust CT tracking tube and native RAW/D2T moving sampled funnel. Optional false runs four new tests; no general safety or WCET.\n' ...
 'REV049: four tests, closer fixed obstacles, diagonal/curved CT candidates, full-box CT funnel CBF projection, signed DT endpoint and selected held route. Optional false runs new four tests; third argument REV048 runs preceding four, REV048_049 runs both suites. No general safety or WCET.\n' ...
 'REV050: free-state ray kernel CT/DT RAW/D2T, exact vertical CT viability benchmark, translated non-stopping family. Limited internal radius and ray geometry; not a maximal kernel. Optional false runs three REV050 tests.\n' ...
 'REV051: exact CT/DT vertical maximal kernel comparison, noncontracting oscillatory axial terminal, head-on predecessor, scalar safe-action and full-state multi-hold predecessor. Default false runs six tests. Not general full-state CBF or WCET.\n' ...
 'REV052: directional planar swing, tilted relative-energy/attitude budgets, convex sampled action gate and active filter, yaw-fixed audit. No general maximum kernel or WCET.\n' ...
 'No claim of MATLAB execution before delivery. Optimization Toolbox required for LP/QP tests.\n']);fclose(fid);
files=dir(work);files={files(~[files.isdir]).name};tmp=fullfile(root,'CBF_METHOD_TEST_RESULTS.zip');
if isfile(tmp),delete(tmp);end;zip(tmp,files,work);fprintf('Results: %s\n',tmp);disp(summary);
end
function finish(w,p,r,d)
cd(d);path(p);rng(r);if isfolder(w),rmdir(w,'s');end
end
function x=hover(P)
x=[1;0;0;0;zeros(3,1);0;0;2;zeros(3,1);0;0;-1;zeros(3,1)];
end
function x=sample(P,k)
x=hover(P);if k==1,return;end
 a=.25*randn(3,1);a=a*min(1,.28/max(norm(a),eps));x(1:4)=[sqrt(1-a'*a);a];x(5:7)=.5*randn(3,1);x(11:13)=.5*randn(3,1);
 th=.7*rand;az=2*pi*rand;x(14:16)=[sin(th)*cos(az);sin(th)*sin(az);-cos(th)];
 w=.7*randn(3,1);q=x(14:16);x(17:19)=w-q*(q'*w);
end
function p=obs(c,r)
p=struct('kind','sphere','center',c(:),'R',eye(3),'params',struct('radius',r));
end
function o=opts()
o=struct('substeps',12,'decay',4,'bodyDeg',40,'cableDeg',60,'bodyRatePenalty',.0105,'tensionMin',.05,'groundZ',0,'margin',1e-9);
end
function G=geometry(P)
G=CBF_COMMON_GEOMETRY(P);G.cableAxisShort=.2;G.cableAxisLong=P.cableL/2+.02;G.cableCenterFromLoad=.5;
end
function [mn,mx]=cone(n,deg)
% Exact extrema of n'*q on the closed downward unit cone.
a=acos(max(-1,min(1,-n(3))));b=deg*pi/180;
mx=cos(max(0,a-b));mn=-cos(max(0,pi-a-b));
end
function v=offset_min(n,c,deg)
[a,b]=cone(n,deg);v=min(c*a,c*b);
end
function d=directional_offset(n,P,G,deg)
f=P.m/(P.m+P.mL);L=P.cableL;
a=offset_min(n,(f-1)*L,deg);b=offset_min(n,f*L,deg);
d=[a-G.droneSafetyRadius;min(a,b)-G.cableSafetyRadius;b-G.loadSafetyRadius];
end
function r=geometry_test(P,H) %#ok<INUSD>
G=geometry(P);o=struct('cableEnabled',true,'cableDeg',60,'cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',.1);
s=shift_shapes(P,G,o);c=com_shapes(P,G,o);f=P.m/(P.m+P.mL);L=P.cableL;
minShift=inf;minCom=inf;minDir=inf;dirVsSphere=inf;ground=zeros(3,3);x=hover(P);pG=x(8:10)-f*L*x(14:16);
for k=1:1500
 th=pi/3*rand;az=2*pi*rand;q=[sin(th)*cos(az);sin(th)*sin(az);-cos(th)];n=randn(3,1);n=n/norm(n);pL=zeros(3,1);pG0=pL-f*L*q;
 % descriptor order: cable, drone, load; compare load / drone balls and true capsule
 trueMin=[min(n'*(pL-L*q),n'*pL)-G.cableSafetyRadius;n'*(pL-L*q)-G.droneSafetyRadius;n'*pL-G.loadSafetyRadius];
 for j=1:3
  aa=s(j);bb=c(j);a=n'*(pL-aa.fraction*L*q+aa.worldOffset)-sqrt(aa.short^2+(aa.long^2-aa.short^2)*(n'*q)^2);
  b=n'*(pL-bb.fraction*L*q+bb.worldOffset)-bb.short;
  % ID4 cable ellipse may not contain full *safety* capsule near endpoints; union with balls is a separate check.
  if j~=1,minShift=min(minShift,trueMin(j)-a);end
  if j~=1,minCom=min(minCom,trueMin(j)-b);end
 end
 dd=directional_offset(n,P,G,60);dd=dd([2 1 3]);minDir=min(minDir,min(trueMin-n'*pG0-dd));
 for j=1:3
  bb=c(j);old=n'*(pG0+bb.worldOffset)-bb.short;dirVsSphere=min(dirVsSphere,n'*pG0+dd(j)-old);
 end
end
n=[0;0;1];dd=directional_offset(n,P,G,60);dd=dd([2 1 3]);
for j=1:3
 aa=s(j);bb=c(j);q=x(14:16);ground(j,:)=[n'*(x(8:10)-aa.fraction*L*q+aa.worldOffset)-aa.long,n'*(pG+bb.worldOffset)-bb.short,n'*pG+dd(j)];
end
r=struct('passed',min([minShift,minCom,minDir])>=-1e-10,'scope','Support inequalities (finite probes); full capsule directional analytic bound; old cable ellipse endpoints excluded from individual-ball tests','minShift',minShift,'minCom',minCom,'minDirectional',minDir,'minDirectionalImprovement',dirVsSphere,'ground',ground,'groundOrder',{{'cable','drone','load'}});
r.cases=table({'cable';'drone';'load'},ground(:,1),ground(:,2),ground(:,3),'VariableNames',{'Body','Shifted','COMSphere','COMDirectional'});
end
function h=ct_rows(x,T,Td,w,P,n,offset)
J=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);X=J.stateTaylor;f=P.m/(P.m+P.mL);
z=n'*(X(8:10,:)-f*P.cableL*X(14:16,:));z(1)=z(1)+offset;
% coefficients are ordinary Taylor coefficients; (D+lambda_i) recursion.
h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for i=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(i)*z(1:end-1);h(i+1)=z(1);end
end
function r=ct_test(P,H)
G=geometry(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,8);maxErr=0;
for k=1:20
 x=sample(P,k);if k<=5,x=hover(P);x(11:13)=[.25*k;0;0];end
 n=[-1;0;0];if k>5,n=randn(3,1);n=n/norm(n);end
 d=directional_offset(n,P,G,60);f=P.m/(P.m+P.mL);pG=x(8:10)-f*P.cableL*x(14:16);
 % Set 3 positive but close clearances; all share same normal. Add ground.
 N=[repmat(n,1,3),repmat([0;0;1],1,3)];off=[(.03*k-n'*pG)*ones(3,1);directional_offset([0;0;1],P,G,60)];
 % first three offsets imply specified synthetic fixed-plane clearances,
 % not a single obstacle geometry. record as a feasibility stress test.
 A=zeros(6,3);b=zeros(6,1);lower=zeros(6,4);w=[123;.3;-.6];
 for j=1:6
  a=ct_rows(x,mg,0,zeros(3,1),P,N(:,j),off(j));b(j)=a(5);lower(j,:)=a(1:4);
  for l=1:3,e=zeros(3,1);e(l)=1;v=ct_rows(x,mg,0,e,P,N(:,j),off(j));A(j,l)=v(5)-a(5);end
  v=ct_rows(x,mg,0,w,P,N(:,j),off(j));maxErr=max(maxErr,abs(v(5)-b(j)-A(j,:)*w)/(1+abs(v(5))));
 end
 % Physical Bernstein box for constant ddT, zero initial Tdot.
 lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];
 rho=NaN;u=nan(3,1);flag=NaN;scale=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));
 if exist('linprog','file')==2
  % normalized physical input coordinates prevent scale-induced conditioning.
  S=diag(max(abs(lo),abs(hi)));AA=A*S;
  [v,~,flag]=linprog([0;0;0;-1],[-AA./scale,ones(6,1)],b./scale,[],[],[lo./diag(S);-Inf],[hi./diag(S);Inf],optimoptions('linprog','Display','none'));
  if flag>0,rho=v(4);u=S*v(1:3);end
 end
 rows(end+1,:)={k,min(lower,[],'all'),min(b),min(vecnorm(A,2,2)),rho,flag,norm(u(2:3)),min(A*u+b)}; %#ok<AGROW>
end
r=struct('passed',maxErr<1e-7,'scope','CT geometric rows only; not full angle/tension QP or intersample proof','affineError',maxErr,'cases',cell2table(rows,'VariableNames',{'Case','LowerMin','NominalLastMin','MinRowNorm','JointMargin','LPFlag','TorqueNorm','AppliedLastMin'}));
end
function [z,be]=blockerr(a,b)
z=a-b;be=[norm(z(1:4));norm(z(5:7));norm(z(8:10));norm(z(11:13));norm(z(14:16));norm(z(17:19))];
end
function r=tube_test(P,H)
o=opts();mg=(P.m+P.mL)*P.gravity;rows=cell(0,10);bad=false;accepted=0;
for k=1:40
 x=sample(P,k);u=[mg+4*(2*rand-1);.8*(2*rand(3,1)-1)];p=obs([4;0;3],.4);
 if k==1,u=[mg;0;0;0];end
 if k==2,x=hover(P);u=[21;0;0;0];end
 if k==3,x=hover(P);u=[mg;1.1;0;0];end
 if k==4,x=hover(P);p=obs(x(8:10),.4);end
 if k==5,x=hover(P);x(11)=1.5;p=obs([.98;0;2],.4);end
 t=tic;a=rev010_tube(x,u,P,H,p,o);ms=1000*toc(t);b=research_tube(x,u,P,H,p,o,zeros(6,1),true);
 ok=all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1]);ee=NaN;iv=NaN;ev=NaN;
 if a.tubeValid
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,H,101),x,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,e]=blockerr(X(end,:)',a.endCenter);ee=max(e-a.endRadius);
  vals=zeros(size(X,1),numel(a.names));for j=1:size(X,1),vals(j,:)=gaps(X(j,:)',zeros(6,1),u,P,CBF_COMMON_GEOMETRY(P),a.planes,o)';end
  iv=min(min(vals,[],1)'-a.intervalLower);ev=min(vals(end,:)'-a.terminalLower);
  bad=bad||ee>1e-8||iv<-1e-8||ev<-1e-8;
 end
 if b.passed,accepted=accepted+1;end
 if ~ok||k==4,bad=bad||b.passed;end
 rows(end+1,:)={k,ok,a.passed,b.passed,a.tubeValid,ee,iv,ev,ms,min(a.residual)}; %#ok<AGROW>
end
r=struct('passed',~bad&&accepted>0,'scope','REV010 evaluator alone not input gate; research variant adds gate; finite independent ODE tests','cases',cell2table(rows,'VariableNames',{'Case','InputBox','OldEvaluatorPassed','NewEvaluatorPassed','TubeValid','EndErrorExcess','IntervalGapExcess','EndGapExcess','EvalMs','MinResidual'}));
end
function [F,q,B,b3,Bt]=force_data(x,T,P)
[~,a]=CBF_COMMON_MODEL(x,[T;0;0;0],P);b3=a.b3;q=x(14:16);v=x(1:4);s=v(1);z=v(2:4);R=(s*s-z'*z)*eye(3)+2*z*z'+2*s*[0 -z(3) z(2);z(3) 0 -z(1);-z(2) z(1) 0];Bt=[-R(:,2)/P.J(1),R(:,1)/P.J(2)];B=[b3,T*Bt];F=T*b3;
end
function r=coordinate_test(P)
err=0;minsv=inf;minsv6=inf;minT=inf;M=P.m+P.mL;L=P.cableL;T=M*P.gravity;
for k=1:100
 x=sample(P,k);[F,q,B,b3,Bt]=force_data(x,T,P);[dx,a]=CBF_COMMON_MODEL(x,[T;0;0;0],P);qd=a.pTdot;qdd=cross(dx(17:19),q)+cross(x(17:19),qd);
 eta=(P.m*L*(qd'*qd)-q'*F)/M;Frec=M*(a.aLoad+[0;0;P.gravity])-P.m*L*qdd;
 Trec=(P.m*L*(qd'*qd)-M*eta)/(q'*b3);qrec=-(a.aLoad+[0;0;P.gravity])/eta;
 err=max(err,max([norm(F-Frec),abs(T-Trec),norm(q-qrec)]));E=null(q');D=[-q'/M;-E'/(P.m*L)]*B;minsv=min(minsv,min(svd(D)));
 C=-T/(P.m*L)*(eye(3)-b3*q'/(q'*b3))*Bt;B6=[-q,-eta*C];minsv6=min(minsv6,min(svd(B6)));minT=min(minT,eta*P.mL);
end
r=struct('passed',err<1e-9&&minsv>0&&minsv6>0&&minT>0,'scope','R1 exact coordinate and flatness acceleration/force reconstruction; tension 6 coefficient rank; no controller','maxError',err,'minSingularR1',minsv,'minSingularTension6',minsv6,'minTension',minT);
end
function b=icb2(x,n,c,P)
% b0=n'*p-c, b1=n'*v+lambda0*b0. exact inf over raw thrust box.
M=P.m+P.mL;L=P.cableL;[~,a]=CBF_COMMON_MODEL(x,zeros(4,1),P);h=n'*x(8:10)-c;v=n'*x(11:13);q=x(14:16);b0=h;b1=v+2*h;
D=(n'*q)*(q'*a.b3)/M;b2=n'*a.aLoad+2*v+4*b1+min(0,20*D);b=[b0;b1;b2];
end
function r=iccbf_test(P)
x=hover(P);n=[1;0;0];h=.3;c=-h;err=0;
for k=1:100
 z=sample(P,k);b=icb2(z,n,c,P);vv=zeros(21,1);for j=0:20,[~,a]=CBF_COMMON_MODEL(z,[j;0;0;0],P);vv(j+1)=n'*a.aLoad+2*n'*z(11:13)+4*b(2);end;err=max(err,abs(b(3)-min(vv)));
end
e=1e-6;xp=x;xm=x;xp(14:16)=[e;0;-sqrt(1-e^2)];xm(14:16)=[-e;0;-sqrt(1-e^2)];b=icb2(x,n,c,P);bp=icb2(xp,n,c,P);bm=icb2(xm,n,c,P);left=(b(3)-bm(3))/e;right=(bp(3)-b(3))/e;
r=struct('passed',err<1e-10&&abs(left-right)>1,'scope','Exact raw-input b2; EXPECTED kink at n*q=0 prohibits naive smooth recursive Lie derivatives','maxInfError',err,'leftDerivative',left,'rightDerivative',right);
end
function r=rom_test(P)
x=hover(P);q=x(14:16);n=[1;0;0];M=P.m+P.mL;L=P.cableL;h=.1;x(11)=-1;
% H1 = n*v + 2 h, derivative+4H1: F coefficient exactly zero at horizontal hover.
A=(n'*q)*q'/M;b=-P.gravity*n(3)-P.m*L/M*(n'*q)*norm(cross(x(17:19),q))^2+2*n'*x(11:13)+4*(n'*x(11:13)+2*h);
% Even unrestricted F cannot repair this particular HOCBF condition.
r=struct('passed',norm(A)<1e-12&&b<0,'scope','EXPECTED counterexample: naive ROM distance/velocity CBF not valid on geometric safe set; Backstepping/DRD require a different certified H0; Rectified must check drift at degeneracy','h',h,'H1',n'*x(11:13)+2*h,'forceRow',A,'lastDrift',b);
end

function sh=shift_shapes(P,G,o)
% Generated descriptor: center=pL-fraction*L*q+worldOffset.
sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{},'worldOffset',{});
if o.cableObstacleEnabled,sh(end+1)=shift_shapes_mk('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE',zeros(3,1));end
if o.droneSphereEnabled,sh(end+1)=shift_shapes_mk('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY',zeros(3,1));end
if o.loadSphereEnabled
    s=o.offset;r=G.loadSafetyRadius;assert(s>0&&s<P.cableL&&r>0,'CBFGeometry:Shift');
    sh(end+1)=shift_shapes_mk('LOAD_PROTECT_ELLIPSOID',s/P.cableL,sqrt(r*(r+s)),r+s,'GROUND_LOAD',zeros(3,1));
end
end
function s=shift_shapes_mk(t,f,b,a,g,v)
s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g,'worldOffset',v);
end

function sh=com_shapes(P,G,o)
% Generated descriptor: center=pL-fraction*L*q+worldOffset.
sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{},'worldOffset',{});
% Fixed-orientation envelopes relative to system COM. For any q in
% the configured downward cone, ||q+e3||<=2 sin(theta/2).
% Cable uses its circumscribed sphere; conservative but exact containment.
assert(o.cableEnabled && o.cableDeg>0 && o.cableDeg<90,'CBFGeometry:ConeRequired');
f=P.m/(P.m+P.mL);L=P.cableL;d=2*sind(o.cableDeg/2);
if o.cableObstacleEnabled,sh(end+1)=env('COM_CABLE',G.cableCenterFromLoad,G.cableAxisLong,'GROUND_CABLE',f,L,d);end
if o.droneSphereEnabled,sh(end+1)=env('COM_DRONE',1,G.droneSafetyRadius,'GROUND_BODY',f,L,d);end
if o.loadSphereEnabled,sh(end+1)=env('COM_LOAD',0,G.loadSafetyRadius,'GROUND_LOAD',f,L,d);end
end
function s=com_shapes_mk(t,f,b,a,g,v)
s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g,'worldOffset',v);
end
function s=env(t,f0,r,g,f,L,d)
c=(f-f0)*L;rr=r+abs(c)*d;s=com_shapes_mk(t,f,rr,rr,g,[0;0;-c]);
end

function out=rev010_tube(x,u,P,dt,parts,opt)
% One-step barrier decay and full interval enclosure, real-arithmetic proof.
% Block radii: quaternion, omega, load p, load v, cable q, cable omega.
% Exact quaternion and q are unit; numerical centers projected to unit.
% Obstacles static during hold. No estimator or numerical roundoff proof.
N=opt.substeps;h=dt/N;z=x(:);u=u(:);r0=zeros(6,1);
assert(abs(norm(z(1:4))-1)<1e-10 && abs(norm(z(14:16))-1)<1e-10,'CBFDT:UnitState');
assert(P.m>0 && P.mL>0 && P.cableL>0 && P.gravity>0 && all(P.J>0),'CBFDT:Parameters');
z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=blocknorm(z-x(:));
G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(z,P,G,parts,opt);
[g0,names]=gaps(z,r0,u,P,G,planes,opt);ng=numel(g0);
% Last row is tension (input-dependent): enforce positivity, no decay.
stateRows=1:ng-1;target=zeros(ng,1);target(stateRows)=exp(-opt.decay*dt)*g0(stateRows);
minTube=inf(ng,1);valid=true;maxRadius=zeros(6,1);
for k=1:N
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 % Find a verified supersolution of the first-exit tube inequality.
 for it=1:18
  need=r0+h*(v+variation(z,u,P,r))+1e-12;
  if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<r0+h*(v+variation(z,u,P,r))+1e-12)
  valid=false;break
 end
 minTube=min(minTube,gaps(z,r,u,P,G,planes,opt));maxRadius=max(maxRadius,r);
 % Integrate error of derivative relative to f(z); exact solution exists in tube.
 r0=r0+h*variation(z,u,P,r);zn=z+h*f;
 a=zn(1:4);q=zn(14:16);if min(norm(a),norm(q))<1e-12,valid=false;break;end
 zn(1:4)=a/norm(a);zn(14:16)=q/norm(q);
 r0=r0+blocknorm(zn-(z+h*f));z=zn;
end
if valid
 gEnd=gaps(z,r0,u,P,G,planes,opt);res=[g0;minTube;gEnd-target]-opt.margin;
else
 gEnd=-1e6*ones(ng,1);res=-1e6*ones(3*ng,1);
end
out=struct('residual',res,'initial',g0,'intervalLower',minTube,'terminalLower',gEnd, ...
 'terminalTarget',target,'names',{names},'tubeValid',valid,'endCenter',z,'endRadius',r0, ...
 'maxRadius',maxRadius,'planes',{planes},'passed',valid&&all(res>=0),'recursiveFeasible',false);
end
function v=blocknorm(x)
v=[norm(x(1:4));norm(x(5:7));norm(x(8:10));norm(x(11:13));norm(x(14:16));norm(x(17:19))];
end
function D=variation(z,u,P,r)
% Difference of exact vector field at any unit state in block ball and center.
[~,a]=CBF_COMMON_MODEL(z,u,P);q=z(14:16);w=z(5:7);wc=z(17:19);T=abs(u(1));M=P.m+P.mL;L=P.cableL;
% ||b3(Q)-b3(Qc)|| <= 2||Q-Qc|| for unit quaternions.
db=2*r(1);dqdot=r(6)+norm(wc)*r(5);
S=u(1)*dot(q,a.b3)-P.m*L*dot(a.pTdot,a.pTdot);
dS=T*(r(5)+db)+P.m*L*(2*norm(a.pTdot)+dqdot)*dqdot;
D=[.5*(r(2)+norm(w)*r(1)); ...
 (max(P.J)-min(P.J))/min(P.J)*(2*norm(w)+r(2))*r(2); ...
 r(4);(dS+abs(S)*r(5))/M;dqdot;T/(P.m*L)*(r(5)+db)];
end
function planes=makeplanes(z,P,G,parts,opt)
if isfield(opt,'fixedPlanes'),planes=opt.fixedPlanes;return;end
q=z(14:16);pL=z(8:10);pQ=pL-P.cableL*q;pc=[pQ,(pQ+pL)/2,pL];
planes=struct('n',{},'c',{},'support',{},'body',{},'name',{});
for j=1:numel(parts)
 a=parts(j);c=a.center(:);assert(numel(c)==3&&all(isfinite(c)),'CBFDT:ObstacleCenter');
 switch char(a.kind)
 case 'sphere',ax=repmat(a.params.radius,3,1);R=eye(3);
 case 'ellipsoid',ax=a.params.axes(:);R=a.R;
 otherwise,error('CBFDT:ObstacleKind','Unsupported obstacle kind');
 end
 assert(numel(ax)==3&&all(isfinite(ax))&&all(ax>0)&&isequal(size(R),[3 3])&&all(isfinite(R(:)))&&norm(R'*R-eye(3),'fro')<1e-8,'CBFDT:ObstacleShape');
 for b=1:3
  pt=pc(:,b);if b==2,t=min(1,max(0,dot(c-pQ,pL-pQ)/P.cableL^2));pt=pQ+t*(pL-pQ);end
  n=pt-c;if norm(n)<1e-12,n=[1;0;0];else,n=n/norm(n);end
  if isfield(opt,'planeMode')&&any(strcmp(opt.planeMode,{'METRIC','CLOSEST'})),n=plane_normal25(z,P,G,a,b,opt,n);end
  if isfield(opt,'planeMode')&&strcmp(opt.planeMode,'CLOSEST'),[n,~]=closest_plane27(z,P,G,a,b,n);end
  planes(end+1)=struct('n',n,'c',c,'support',norm(ax.*(R'*n)),'body',b,'name',sprintf('OBS%d_BODY%d',j,b)); %#ok<AGROW>
 end
end
for b=1:3,planes(end+1)=struct('n',[0;0;1],'c',[0;0;opt.groundZ],'support',0,'body',b,'name',sprintf('GROUND%d',b));end
end
function [v,names]=gaps(z,r,u,P,G,planes,opt)
[~,a]=CBF_COMMON_MODEL(z,u,P);q=z(14:16);L=P.cableL;w=z(5:7);wc=z(17:19);v=zeros(numel(planes)+3,1);names=cell(size(v));
for j=1:numel(planes)
 p=planes(j);n=p.n;dL=dot(n,a.pLoad-p.c)-r(3);dQ=dot(n,a.pDrone-p.c)-r(3)-L*r(5);
 switch p.body
 case 1,v(j)=dQ-G.droneSafetyRadius-p.support;
 case 2,v(j)=min(dL,dQ)-G.cableSafetyRadius-p.support;
 case 3,v(j)=dL-G.loadSafetyRadius-p.support;
 end
 if isfield(opt,'geometryMode')
  if opt.geometryMode==2 && p.body==3
   sh=.1; aL=G.loadSafetyRadius+sh; bL=sqrt(G.loadSafetyRadius*aL);
   t=dot(n,q);rho=sqrt(bL^2+(aL^2-bL^2)*t^2);
   % Lipschitz bound in q for support function; no unit normalization inside bound.
   v(j)=dot(n,a.pLoad-sh*q-p.c)-r(3)-sh*r(5)-rho-(aL^2-bL^2)/bL*r(5)-p.support;
  elseif opt.geometryMode==3
   ell=P.m*L/(P.m+P.mL);dd=directional_offset(n,P,G,opt.cableDeg);
   v(j)=dot(n,a.pLoad-ell*q-p.c)-r(3)-ell*r(5)+dd(p.body)-p.support;
  end
 end
 names{j}=p.name;
end
% State-only energy-like barriers imply pure angle bounds.
k=numel(planes);cl=P.m*L/(2*(P.m+P.mL)*P.gravity);dqdot=r(6)+norm(wc)*r(5);
v(k+1)=a.b3(3)-2*r(1)-cosd(opt.bodyDeg)-opt.bodyRatePenalty*(norm(w(1:2))+r(2))^2;
v(k+2)=-q(3)-r(5)-cosd(opt.cableDeg)-cl*(norm(a.pTdot)+dqdot)^2;
% Tension lower: centripetal term nonnegative; retain certified lower square.
v(k+3)=P.mL/(P.m+P.mL)*(P.m*L*max(0,norm(a.pTdot)-dqdot)^2-u(1)*(dot(q,a.b3)+r(5)+2*r(1)))-opt.tensionMin;
names(k+1:k+3)={'BODY_ENERGY';'CABLE_ENERGY';'TENSION'};
end

function out=research_tube(x,u,P,dt,parts,opt,initialRadius,doDecay)
% Same real-arithmetic tube inequality as REV010. Accept a certified initial
% block radius for concatenating distinct ZOH intervals. Do not reset error.
% Bound inputs here as well as in an eventual optimizer; fail closed.
x=x(:);u=u(:);initialRadius=initialRadius(:);assert(numel(initialRadius)==6&&all(isfinite(initialRadius))&&all(initialRadius>=0));
assert(numel(u)==4&&all(isfinite(u))&&dt>0&&opt.substeps>=1&&mod(opt.substeps,1)==0);
if any(u<[0;-1;-1;-1])||any(u>[20;1;1;1])
 out=struct('passed',false,'tubeValid',false,'status','INPUT_BOX_REJECTED','residual',-ones(3*(3*numel(parts)+6),1));return
end
assert(abs(norm(x(1:4))-1)<1e-10&&abs(norm(x(14:16))-1)<1e-10,'CBFMethod:UnitCenter');
assert(P.m>0&&P.mL>0&&P.cableL>0&&P.gravity>0&&all(P.J>0));
N=opt.substeps;h=dt/N;z=x;z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=initialRadius+blocknorm(z-x);
G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(z,P,G,parts,opt);[g0,names]=gaps(z,r0,u,P,G,planes,opt);ng=numel(g0);
target=zeros(ng,1);
if doDecay
 % For uncertain initial states use an upper bound on the same fixed-plane
 % gap, not a lower bound. Quadratic rate penalties have symmetric upper
 % deviation bounded by their one-sided lower deviation.
 gc=gaps(z,zeros(6,1),u,P,G,planes,opt);upper=2*gc-g0;
 target(1:ng-1)=exp(-opt.decay*dt)*upper(1:ng-1);
end
minTube=inf(ng,1);maxRadius=zeros(6,1);valid=true;
stageOn=isfield(opt,'affineStages');if stageOn,ac=opt.affineStages;st0=ac.C*z+ac.offset-ac.blockNorm*r0;stStart=st0;stMin=st0;end
for k=1:N
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 for it=1:18
  need=r0+h*(v+variation(z,u,P,r))+1e-12;
  if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<r0+h*(v+variation(z,u,P,r))+1e-12),valid=false;break;end
 minTube=min(minTube,gaps(z,r,u,P,G,planes,opt));maxRadius=max(maxRadius,r);
 Dv=variation(z,u,P,r);
 if stageOn
  % Integral of a constant derivative lower bound on the certified block ball.
  dl=ac.C*f-ac.blockNorm*Dv;direct=ac.C*z+ac.offset-ac.blockNorm*r;
  stMin=min(stMin,max(direct,stStart+min(0,h*dl)));stEnd=stStart+h*dl;
 end
 r0=r0+h*Dv;zn=z+h*f;
 if min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,valid=false;break;end
 zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));
 r0=r0+blocknorm(zn-(z+h*f));z=zn;
 if stageOn,stStart=max(stEnd,ac.C*z+ac.offset-ac.blockNorm*r0);end
end
if valid,gEnd=gaps(z,r0,u,P,G,planes,opt);res=[g0;minTube;gEnd-target]-opt.margin;
else,gEnd=-1e6*ones(ng,1);res=-1e6*ones(3*ng,1);end
out=struct('residual',res,'initial',g0,'intervalLower',minTube,'terminalLower',gEnd,'terminalTarget',target,'names',{names},'tubeValid',valid,'endCenter',z,'endRadius',r0,'maxRadius',maxRadius,'planes',{planes},'passed',valid&&all(res>=0),'recursiveFeasible',false);
if stageOn
 if ~valid,stMin=-inf(size(st0));stStart=stMin;end
 out.stageLower=stMin;out.stageTerminal=stStart;out.passed=out.passed&&all(stMin>=opt.margin)&&all(stStart>=opt.margin);
end
end

function [A,B]=hover_linear(P)
% Reduced 16-dimensional chart: attitude vector, body omega, load position,
% load velocity, cable xy, cable angular velocity xy; physical wc*q=0.
A=zeros(16);B=zeros(16,4);M=P.m+P.mL;T=M*P.gravity;
A(1:3,4:6)=.5*eye(3);A(7:9,10:12)=eye(3);A(10:11,13:14)=-P.gravity*eye(2);
B(12,1)=1/M;B(4:6,2:4)=diag(1./P.J);
J2=[0 -1;1 0];A(13:14,15:16)=J2;A(15:16,1:2)=2*T/(P.m*P.cableL)*eye(2);A(15:16,13:14)=T/(P.m*P.cableL)*J2;
end
function x=unchart(z,p)
a=z(1:3);q=z(13:14);c=z(15:16);assert(norm(a)<1&&norm(q)<1);
qz=-sqrt(1-q'*q);x=[sqrt(1-a'*a);a;z(4:6);p+z(7:9);z(10:12);q;qz;c;-q'*c/qz];
end
function z=chart(x,p)
z=[x(2:4);x(5:7);x(8:10)-p;x(11:13);x(14:15);x(17:18)];
end
function f=chart_rhs(z,u,P,p)
d=CBF_COMMON_MODEL(unchart(z,p),u,P);f=[d(2:4);d(5:7);d(8:10);d(11:13);d(14:15);d(17:18)];
end
function [K,S]=riccati(Ad,Bd,varargin)
Q=diag([4*ones(1,3),.5*ones(1,3),4*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);R=diag([.2 1 1 1]);
if ~isempty(varargin),Q=varargin{1};R=varargin{2};end
if exist('dlqr','file')==2
 [K,S]=dlqr(Ad,Bd,Q,R);K=-K;
else
 S=Q;
 for k=1:30000
  N=Q+Ad'*S*Ad-Ad'*S*Bd*((R+Bd'*S*Bd)\(Bd'*S*Ad));N=(N+N')/2;
  if norm(N-S,'fro')<=1e-12*(1+norm(S,'fro')),S=N;break;end
  S=N;
 end
 K=-(R+Bd'*S*Bd)\(Bd'*S*Ad);
end
S=(S+S')/2;
end
function c=local_set(P,H,p)
% Conditional analytic invariant set under actual ZOH feedback u=u0+K*z_k.
% Not a grid certificate. The bound applies to all states in the chart ball.
assert(P.dstx==0&&P.dsty==0,'CBFMethod:DisturbanceUnsupported');
[A,B]=hover_linear(P);M=P.m+P.mL;T=M*P.gravity;L=P.cableL;
E=expm([A B;zeros(4,20)]*H);Ad=E(1:16,1:16);Bd=E(1:16,17:20);[K,S]=riccati(Ad,Bd);C=chol(S);Ci=C\eye(16);D=Ad+Bd*K;
con=norm(C*D*Ci,2);assert(con<1,'CBFMethod:NoContraction');Ap=C*A*Ci;mu=max(eig((Ap+Ap')/2));ex=exp(H*max(0,mu));beta=1+H*ex*norm(C*(A+B*K)*Ci,2);bTube=beta+.1;
idx={1:3,4:6,7:9,10:12,13:14,15:16};k=zeros(6,1);for j=1:6,k(j)=bTube*norm(Ci(idx{j},:),2);end
kg=vecnorm(K*Ci,2,2);a=k(1);w=k(2);q=k(5);wc=k(6);U=kg(1);
% Bound each residual block by coeff*s^2, for ||C z(t)||<=bTube*s,
% initial norm s, chart |a|,|q_xy|<=.5, admissible T<=20.
coef=[.75*a*w; (max(P.J)-min(P.J))/min(P.J)*w*w;0; ...
 P.gravity*q*q+2*U*q/M+(40*(q+a)^2+4*P.m*L*wc*wc)/M; ...
 1.5*q*wc; (20*(3*a*a+q*q+4*q*a)+2*U*(q+a))/(P.m*L)];
Cnl=0;for j=1:6,Cnl=Cnl+norm(C(:,idx{j}),2)*coef(j);end
 gain=H*ex*Cnl;
% Strict first-exit and contraction; chart and physical input box.
limits=[(bTube-beta)/max(gain,eps);(1-con)/max(gain,eps);.5/a;.5/q;min(T,20-T)/max(U,eps);1./max(kg(2:4),eps)];
assert(T>0&&T<20);R=.5*min(limits);G=CBF_COMMON_GEOMETRY(P);o=opts();
% Physical geometry along entire tube, static obstacle in a halfspace x=3.6.
% All hover centers share x=0, use n=[-1;0;0] for sphere [4,0,3], r=.4.
for i=1:30
 tlo=T-U*R;bb=1-2*(a*R)^2-cosd(o.bodyDeg)-o.bodyRatePenalty*(w*R)^2;
 cl=P.m*L/(2*M*P.gravity);ee=1-(q*R)^2-cosd(o.cableDeg)-cl*(2*wc*R)^2;
 ten=P.mL/M*tlo*(1-2*((a+q)*R)^2)-o.tensionMin;
 dispL=k(3)*R;dispQ=dispL+2*L*q*R;
 ground=min([p(3)-dispL-G.loadSafetyRadius,p(3)+L-dispQ-G.droneSafetyRadius,p(3)-max(dispL,dispQ)-G.cableSafetyRadius]);
 side=3.6-max([dispL+G.loadSafetyRadius,dispQ+G.droneSafetyRadius,max(dispL,dispQ)+G.cableSafetyRadius]);
 if min([bb,ee,ten,ground,side])>0,break;end;R=R/2;
end
passed=R>0&&min([bb,ee,ten,ground,side])>0&&con+gain*R<1&&beta+gain*R<bTube;
c=struct('passed',passed,'R',R,'S',S,'C',C,'K',K,'u0',[T;0;0;0],'p',p,'A',A,'B',B,'Ad',Ad,'Bd',Bd,'contractionLinear',con,'contractionBound',con+gain*R,'beta',beta,'tubeFactor',bTube,'nonlinearGain',gain,'blockFactors',k,'inputFactors',kg,'positionRadius',R*norm(Ci(7:9,:),2),'margins',[bb,ee,ten,ground,side]);
end
function r=invariant_test(P,H)
rows=cell(0,9);sets=cell(3,1);bad=false;
for m=1:3
 Q=P;masses=[.01 .14 .30];Q.mL=masses(m);p=[0;0;2];c=local_set(Q,H,p);sets{m}=c;
 % Verify linearization against the exact source (not used for proof).
 J=zeros(16,16);U=zeros(16,4);d=1e-6;
 for i=1:16,z=zeros(16,1);z(i)=d;J(:,i)=(chart_rhs(z,c.u0,Q,p)-chart_rhs(-z,c.u0,Q,p))/(2*d);end
 for i=1:4,u=zeros(4,1);u(i)=d;U(:,i)=(chart_rhs(zeros(16,1),c.u0+u,Q,p)-chart_rhs(zeros(16,1),c.u0-u,Q,p))/(2*d);end
 err=max(norm(J-c.A,inf),norm(U-c.B,inf));worst=0;maxTube=0;
 for i=1:12
  z=randn(16,1);z=c.C\(z/norm(z))*c.R;u=c.u0+c.K*z;x=unchart(z,p);
  [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,Q),linspace(0,H,21),x,odeset('RelTol',1e-10,'AbsTol',1e-14));
  ratio=zeros(size(X,1),1);for j=1:size(X,1),ratio(j)=norm(c.C*chart(X(j,:)',p))/c.R;end
  worst=max(worst,ratio(end));maxTube=max(maxTube,max(ratio));
  bad=bad||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);
 end
 bad=bad||~c.passed||err>1e-7||worst>c.contractionBound+1e-5||maxTube>c.tubeFactor+1e-5;
 rows(end+1,:)={Q.mL,c.R,c.positionRadius,c.contractionLinear,c.contractionBound,worst,maxTube,err,min(c.margins)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Analytic local R5 invariant ellipsoid on physical wc*q=0 chart, zero disturbance, specified static environment, real arithmetic; not a usable global obstacle set; sample ODE cross-check','sets',{sets},'cases',cell2table(rows,'VariableNames',{'LoadMass','MetricRadius','PositionOuterRadiusM','LinearContraction','ProvedContractionBound','ODEEndRatio','ODEMaxRatio','LinearizationError','MinSafetyMargin'}));
end
function r=prediction_test(P,H)
% Future inputs intentionally differ. Propagate certified block radius;
% exact state feedback is not falsely simulated by resetting center error.
o=opts();x=hover(P);p=obs([4;0;3],.4);mg=(P.m+P.mL)*P.gravity;
U=[mg mg+.2 mg-.1 mg;0 .01 -.02 0;0 -.015 .01 .01;0 0 .005 0];
z=x;rad=zeros(6,1);actual=x;rows=cell(0,6);ok=true;
for i=1:size(U,2)
 u=U(:,i);b=research_tube(z,u,P,H,p,o,rad,false);
 if ~b.tubeValid,ok=false;rows(end+1,:)={i,false,NaN,NaN,NaN,NaN};break;end
 [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,P),[0 H],actual,odeset('RelTol',1e-11,'AbsTol',1e-13));actual=X(end,:)';[~,be]=blockerr(actual,b.endCenter);e=max(be-b.endRadius);
 ok=ok&&b.passed&&e<=1e-8;rows(end+1,:)={i,b.passed,max(rad),max(b.endRadius),e,min(b.residual)}; %#ok<AGROW>
 z=b.endCenter;rad=b.endRadius;
end
c=local_set(P,H,[0;0;2]);upper=norm(c.C*chart(z,c.p));ix={1:3,4:6,7:9,10:12,13:14,15:16};for j=1:6,upper=upper+norm(c.C(:,ix{j}),2)*rad(j);end
r=struct('passed',ok,'scope','Finite multi-step open-loop candidate, distinct input sequence with propagated error; terminal inclusion evaluated but NOT required for test pass; not backup or recursive predictive filter','inputs',U,'terminalUpper',upper,'terminalRadius',c.R,'terminalContained',ok&&upper<=c.R&&z(1)>rad(1)&&z(16)<-rad(5),'cases',cell2table(rows,'VariableNames',{'Step','IntervalPassed','InitialRadiusMax','EndRadiusMax','EndErrorExcess','MinResidual'}));
end

function r=dt_active_test(P,H)
% Actual 4-variable bounded nonlinear optimization, not registered as a method.
% All final candidates reevaluated; solver convergence is distinct from safety.
o=opts();mg=(P.m+P.mL)*P.gravity;xf=hover(P);xt=xf;xt(1:4)=[cosd(39/2);0;sind(39/2);0];
xc=xf;xc(11)=1.5;xs=xf;xs(14:16)=[sind(45);0;-cosd(45)];xs(17:19)=[0;-.6;0];
far=obs([4;0;3],.4);near=obs([.98;0;2],.4);two=[obs([1.15;0;3],.4),obs([0;1.15;2],.4)];
sc={'tilt_torque',xt,[mg;0;1;0],far;'zero_thrust',xf,[0;0;0;0],far; ...
    'high_torque',xf,[mg;1;-1;0],far;'load_approach',xc,[mg;0;0;0],near; ...
    'two_obstacles_swing',xs,[mg;.7;-.7;0],two};
rows=cell(0,14);details=cell(size(sc,1),1);bad=false;lo=[0;-1;-1;-1];hi=[20;1;1;1];weights=[.1;1;1;1];nMod=0;nTorque=0;
for i=1:size(sc,1)
 x=sc{i,2};nom=sc{i,3};p=sc{i,4};fun=@(v)research_tube(x,v,P,H,p,o,zeros(6,1),true);objective=@(v)sum((weights.*(v-nom)).^2);
 t=tic;a=fun(nom);best=[];bestJ=inf;bestCert=[];flag=NaN;solved=false;solverErr='';
 % Deterministic candidates, not domain restriction. Optimizer may search entire box.
 seeds=[nom,[mg;0;0;0],[mg;0;-1;0],[mg;-1;0;0]];
 for j=1:size(seeds,2)
  v=seeds(:,j);b=fun(v);if b.passed&&objective(v)<bestJ,best=v;bestJ=objective(v);bestCert=b;end
 end
 if ~a.passed&&exist('fmincon','file')==2
  start=nom;if ~isempty(best),start=best;end
  try
   solved=true;[v,~,flag]=fmincon(objective,start,[],[],[],[],lo,hi,@(v)tube_nlc(fun,v),optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',35,'ConstraintTolerance',1e-10));
   v=min(max(v,lo),hi);b=fun(v);if b.passed&&objective(v)<bestJ,best=v;bestJ=objective(v);bestCert=b;end
  catch ME,solverErr=ME.message;
  end
 end
 ms=1000*toc(t);success=~isempty(best);mod=false;torque=NaN;T=NaN;err=NaN;gap=NaN;res=NaN;
 if success
  b=fun(best);mod=norm(best-nom)>1e-8;torque=norm(best(2:4)-nom(2:4));T=best(1);res=min(b.residual);nMod=nMod+mod;nTorque=nTorque+(torque>1e-8);
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,best,P),linspace(0,H,101),x,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,be]=blockerr(X(end,:)',b.endCenter);err=max(be-b.endRadius);
  vv=zeros(size(X,1),numel(b.names));for j=1:size(X,1),vv(j,:)=gaps(X(j,:)',zeros(6,1),best,P,CBF_COMMON_GEOMETRY(P),b.planes,o)';end
  gap=min(min(vv,[],1)'-b.intervalLower);bad=bad||~b.passed||err>1e-8||gap<-1e-8;
 end
 rows(end+1,:)={sc{i,1},a.passed,success,mod,T,torque,solved,flag,ms,err,gap,res,bestJ,solverErr}; %#ok<AGROW>
 details{i}=struct('nominal',a,'candidate',best,'certificate',bestCert);
end
r=struct('passed',~bad&&nMod>0,'scope','Actual independent ZOH optimization; feasible seeds + full-box fmincon, final checks; missing feasible candidate is NOT physical infeasibility; no recursive guarantee','modifiedCount',nMod,'torqueModifiedCount',nTorque,'details',{details},'cases',cell2table(rows,'VariableNames',{'Case','NominalPassed','CandidatePassed','Modified','Thrust','TorqueChangeNorm','SolverUsed','ExitFlag','SearchMs','EndErrorExcess','IntervalGapExcess','MinResidual','Cost','SolverError'}));
end
function [c,e]=tube_nlc(fun,v)
a=fun(v);c=-a.residual;e=[];
end

function h=shape_jet(x,T,Td,w,P,n,s)
J=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);X=J.stateTaylor;
cc=X(8:10,:)-s.fraction*P.cableL*X(14:16,:);cc(:,1)=cc(:,1)+s.worldOffset;
t=n'*X(14:16,:);tt=conv(t,t);rr=(s.long^2-s.short^2)*tt(1:5);rr(1)=rr(1)+s.short^2;
% sqrt of support-radius Taylor series, using rho^2=rr.
y=zeros(1,5);y(1)=sqrt(rr(1));for k=1:4,y(k+1)=(rr(k+1)-sum(y(2:k).*y(k:-1:2)))/(2*y(1));end
z=n'*cc-y;h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for k=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(k)*z(1:end-1);h(k+1)=z(1);end
end
function r=shift_jet_test(P)
G=geometry(P);o=struct('cableEnabled',true,'cableDeg',60,'cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',.1);
s=shift_shapes(P,G,o);T=(P.m+P.mL)*P.gravity;M=P.m+P.mL;L=P.cableL;rows=cell(0,6);err=0;minRank=inf;
for k=1:40
 x=sample(P,k);[~,q,B]=force_data(x,T,P);n=randn(3,1);n=n/norm(n);if k==1,n=[1;0;0];end
 allS=s;z=s(3);z.type='ORIGINAL_LOAD';z.fraction=0;z.short=G.loadSafetyRadius;z.long=z.short;allS(end+1)=z;
 for i=1:numel(allS)
  z=allS(i);aa=shape_jet(x,T,.1,zeros(3,1),P,n,z);A=zeros(1,3);
  for j=1:3,w=zeros(3,1);w(j)=1;v=shape_jet(x,T,.1,w,P,n,z);A(j)=v(5)-aa(5);end
  Pq=eye(3)-q*q';rho=sqrt(z.short^2+(z.long^2-z.short^2)*(n'*q)^2);
  expect=n'*(q*q'/M+(z.fraction*L+(z.long^2-z.short^2)*(n'*q)/rho)*Pq/(P.m*L))*B;
  w=[250;.3;-.4];v=shape_jet(x,T,.1,w,P,n,z);e=max(norm(A-expect,inf)/(1+norm(expect,inf)),abs(v(5)-aa(5)-A*w)/(1+abs(v(5))));err=max(err,e);
  if i<=3,minRank=min(minRank,norm(A));end
  rows(end+1,:)={k,z.type,norm(A),norm(expect),e,A(1)}; %#ok<AGROW>
 end
end
r=struct('passed',err<1e-7&&minRank>0,'scope','Actual D2T jet + analytic fixed-normal shape support derivatives; original load horizontal row expected zero; no intersample guarantee','maxError',err,'minProtectedRowNorm',minRank,'cases',cell2table(rows,'VariableNames',{'Case','Shape','RowNorm','AnalyticNorm','RelativeError','ThrustCoefficient'}));
end


function r=physical_impossibility_test(P,H)
% All measurable inputs satisfying T<=20, not merely ZOH. Initially q=-ez, wc=0.
% ||wc(t)||<=a*t, ||q_horizontal(t)||<=a*t^2/2, ||qdot||<=a*t.
% Integrate horizontal acceleration envelope twice; vertical uses absolute bound.
G=CBF_COMMON_GEOMETRY(P);M=P.m+P.mL;mL=P.m*P.cableL;a=20/mL;
dxy=a/(2*M)*(20*H^4/12+mL*a^2*H^6/30);
dz=(P.gravity+20/M)*H^2/2+mL*a^2/M*H^4/12;
rows=cell(0,8);
for v=[.25 .5 1 1.5 2]
 for gap=[.005 .015 .03 .05 .1]
  radius=G.loadSafetyRadius+.4;d=radius+gap;
  % Distance upper at H: all controls lie in horizontal disc + vertical interval.
  upper=hypot(abs(d-v*H)+dxy,dz);no=upper<radius;
  rows(end+1,:)={v,gap,dxy,dz,upper,radius,radius-upper,no}; %#ok<AGROW>
 end
end
C=cell2table(rows,'VariableNames',{'Speed','InitialGap','HorizontalDeviationBound','VerticalDeviationBound','DistanceUpper','CollisionRadius','ImpossibilityMargin','ProvablyCollisionByH'});
i=C.Speed==1.5 & C.InitialGap==.03;
r=struct('passed',C.ProvablyCollisionByH(i),'scope','Analytic all-input impossibility for exact initial horizontal hover, static sphere, zero disturbance, safety radii; not physical contact of uninflated bodies; no solver assumption','cases',C);
end

function r=dt_fast_test(P,H)
% Full-box sequential linearized candidate QP. Linearization is NOT a proof;
% each candidate must pass original nonlinear whole-interval lower bounds.
o=opts();mg=(P.m+P.mL)*P.gravity;xf=hover(P);xt=xf;xt(1:4)=[cosd(39/2);0;sind(39/2);0];
xc=xf;xc(11)=1.5;xs=xf;xs(14:16)=[sind(45);0;-cosd(45)];xs(17:19)=[0;-.6;0];
far=obs([4;0;3],.4);near=obs([.98;0;2],.4);two=[obs([1.15;0;3],.4),obs([0;1.15;2],.4)];
sc={'tilt_torque',xt,[mg;0;1;0],far;'zero_thrust',xf,[0;0;0;0],far;'high_torque',xf,[mg;1;-1;0],far;'load_approach',xc,[mg;0;0;0],near;'two_obstacles_swing',xs,[mg;.7;-.7;0],two};
assert(exist('quadprog','file')==2,'CBFMethod:OptimizationToolbox');
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);W=diag([4 1 1 1]);qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,12);bad=false;modcount=0;
for k=1:size(sc,1)
 x=sc{k,2};u0=sc{k,3};parts=sc{k,4};nom=u0./S;fun=@(z)research_tube(x,S.*z,P,H,parts,o,zeros(6,1),true);best=[];cost=inf;cnt=0;iter=0;flag=NaN;
 tm=tic;z=min(hi,max(lo,nom));b=fun(z);cnt=cnt+1;nomOK=b.passed;
 if b.passed,best=z;cost=(z-nom)'*W*(z-nom);else
  for it=1:3
   iter=it;J=zeros(numel(b.residual),4);
   for j=1:4
    y=z;step=1e-4;if z(j)+step>hi(j),step=-step;end;y(j)=z(j)+step;
    bb=fun(y);cnt=cnt+1;J(:,j)=(bb.residual-b.residual)/step;
   end
   % Add one common slack only to FIND candidates. Never accept positive-slack violation.
   sca=max(1e-5,max(abs([J,b.residual]),[],2));AA=J./sca;cc=(b.residual-J*z)./sca;
   [y,~,flag]=quadprog(blkdiag(2*W,2e3),[-2*W*nom;1e3],[-AA,-ones(size(AA,1),1)],cc,[],[],[lo;0],[hi;Inf],[],qopt);
   if isempty(y)||any(~isfinite(y)),break;end
   z=min(hi,max(lo,y(1:4)));b=fun(z);cnt=cnt+1;
   if b.passed,best=z;cost=(z-nom)'*W*(z-nom);break;end
  end
  % A small set of feasible candidate seeds, not a restriction of search domain.
  seeds=[[mg;0;0;0]./S,[mg;0;-1;0]./S,[mg;-1;0;0]./S];
  for j=1:size(seeds,2)
   zz=seeds(:,j);bb=fun(zz);cnt=cnt+1;co=(zz-nom)'*W*(zz-nom);
   if bb.passed&&co<cost,best=zz;cost=co;end
  end
 end
 ms=1000*toc(tm);success=~isempty(best);change=NaN;T=NaN;res=NaN;odeEx=NaN;
 if success
  u=S.*best;b=fun(best);T=u(1);change=norm(u(2:4)-u0(2:4));modcount=modcount+(norm(u-u0)>1e-8);res=min(b.residual);
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));odeEx=max(blocknorm(X(end,:)'-b.endCenter)-b.endRadius);bad=bad||~b.passed||odeEx>1e-8;
 end
 rows(end+1,:)={sc{k,1},nomOK,success,T,change,ms,cnt,iter,flag,res,cost,odeEx}; %#ok<AGROW>
end
r=struct('passed',~bad&&modcount>0,'scope','QP candidate search over full box, at most 3 iterations, exact-model tube final gate; finite-difference rows not safety certificate; not global optimum or recursive feasibility','cases',cell2table(rows,'VariableNames',{'Case','NominalPassed','CandidatePassed','Thrust','TorqueChange','SearchMs','TubeEvaluations','QPIterations','ExitFlag','MinResidual','Cost','EndErrorExcess'}));
end

function [r,kr,Gend,lin]=improved_local_set(P,H,p,varargin)
% Tighter blockwise variation-of-constants certificate. Default old feedback.
if isempty(varargin),base=local_set(P,H,p);else,base=varargin{1};end; C=base.C;Ci=C\eye(16);A=base.A;B=base.B;K=base.K;
ix={1:3,4:6,7:9,10:12,13:14,15:16};N=20;Z=expm(abs(A)*H);Db=Z*abs((A+B*K)*Ci);lin=zeros(6,1);Gend=zeros(1,6);Gb=zeros(6);
for l=0:N
 t=H*l/N;E=expm([A B;zeros(4,20)]*t);D=(E(1:16,1:16)+E(1:16,17:20)*K)*Ci;
 for j=1:6,lin(j)=max(lin(j),norm(D(ix{j},:),2));Gend(j)=max(Gend(j),norm(C*E(1:16,ix{j}),2));end
end
for j=1:6
 lin(j)=lin(j)+H/(2*N)*norm(Db(ix{j},:),'fro');
 Gend(j)=H*(Gend(j)+H/(2*N)*norm(abs(C)*Z*abs(A(:,ix{j})),'fro'));
 for l=1:6,Gb(j,l)=H*norm(Z(ix{j},ix{l}),2);end
end
% Grid maxima have analytic Lipschitz padding; not sample-only bounds.
kg=base.inputFactors;M=P.m+P.mL;L=P.cableL;T=M*P.gravity;U=kg(1);con=base.contractionLinear;bestR=0;
for fac=[1.01 1.03 1.05 1.1 1.2 1.5 2]
 k=fac*lin;a=k(1);w=k(2);q=k(5);wc=k(6);
 coef=[.75*a*w;(max(P.J)-min(P.J))/min(P.J)*w*w;0;P.gravity*q*q+2*U*q/M+(40*(q+a)^2+4*P.m*L*wc*wc)/M;1.5*q*wc;(20*(3*a*a+q*q+4*q*a)+2*U*(q+a))/(P.m*L)];
 gain=Gb*coef;gainEnd=Gend*coef;
 cap=min([(k-lin)./max(gain,1e-100);(1-con)/max(gainEnd,eps);.5/a;.5/q;min(T,20-T)/max(U,eps);1./max(kg(2:4),eps)]);
 R=.9*cap;if R>bestR,bestR=R;kr=k;bestGain=gain;bestEnd=gainEnd;end
end
R=bestR;G=CBF_COMMON_GEOMETRY(P);o=opts();a=kr(1);w=kr(2);q=kr(5);wc=kr(6);
for j=1:40
 tlo=T-U*R;bb=1-2*(a*R)^2-cosd(o.bodyDeg)-o.bodyRatePenalty*(w*R)^2;
 cl=P.m*L/(2*M*P.gravity);ee=1-(q*R)^2-cosd(o.cableDeg)-cl*(2*wc*R)^2;
 ten=P.mL/M*tlo*(1-2*((a+q)*R)^2)-o.tensionMin;
 dl=kr(3)*R;dq=dl+2*L*q*R;
 ground=min([p(3)-dl-G.loadSafetyRadius,p(3)+L-dq-G.droneSafetyRadius,p(3)-max(dl,dq)-G.cableSafetyRadius]);
 side=3.6-p(1)-max([dl+G.loadSafetyRadius,dq+G.droneSafetyRadius,max(dl,dq)+G.cableSafetyRadius]);
 if min([bb,ee,ten,ground,side])>0,break;end;R=R/2;
end
r=base;r.R=R;r.positionRadius=R*norm(Ci(7:9,:),2);r.contractionBound=con+bestEnd*R;r.blockFactors=kr;r.margins=[bb,ee,ten,ground,side];r.passed=R>0&&all(lin+bestGain*R<kr)&&r.contractionBound<1&&min(r.margins)>0;r.endpointGain=bestEnd;r.blockGain=bestGain;r.linearBlock=lin;
end
function r=invariant_improved_test(P,H)
rows=cell(0,9);sets=cell(3,1);bad=false;
for i=1:3
 Q=P;ms=[.01 .14 .30];Q.mL=ms(i);p=[0;0;2];old=local_set(Q,H,p);c=improved_local_set(Q,H,p);sets{i}=c;worst=0;ex=-inf;
 for j=1:20
  z=randn(16,1);z=c.C\(z/norm(z))*c.R;u=c.u0+c.K*z;
  [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,Q),linspace(0,H,21),unchart(z,p),odeset('RelTol',1e-11,'AbsTol',1e-14));
  for l=1:size(X,1),y=chart(X(l,:)',p);v=[norm(y(1:3));norm(y(4:6));norm(y(7:9));norm(y(10:12));norm(y(13:14));norm(y(15:16))];ex=max(ex,max(v-c.R*c.blockFactors));end
  worst=max(worst,norm(c.C*chart(X(end,:)',p))/c.R);
 end
 bad=bad||~c.passed||worst>c.contractionBound+1e-6||ex>1e-8;
 rows(end+1,:)={Q.mL,old.positionRadius,c.positionRadius,c.positionRadius/old.positionRadius,c.R,c.contractionBound,worst,ex,min(c.margins)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Blockwise analytic first-exit and endpoint contraction; exact model, local chart, fixed environment, ZOH backup; independent ODE cross-check; still very small set','sets',{sets},'cases',cell2table(rows,'VariableNames',{'LoadMass','OldPositionOuterM','NewPositionOuterM','Improvement','MetricRadius','ContractionBound','ODEMaxRatio','BlockExcess','MinMargin'}));
end

function r=backup_terminal_test(P,H)
% A certificate for a local family, not global backup. Explicit concatenation
% with distinct fixed controls and propagated radii; terminal containment test.
c=improved_local_set(P,H,[0;0;2]);o=opts();o.substeps=48;parts=obs([4;0;3],.4);rows=cell(0,7);details=cell(4,1);bad=false;npass=0;
for j=1:4
 z0=randn(16,1);frac=[.05 .2 .5 .9];z0=c.C\(z0/norm(z0))*c.R*frac(j);z=unchart(z0,c.p);actual=z;rad=zeros(6,1);safe=true;U=zeros(4,4);
 for k=1:4
  u=c.u0+c.K*chart(z,c.p);U(:,k)=u;
  b=research_tube(z,u,P,H,parts,o,rad,false);if ~b.tubeValid||~b.passed,safe=false;break;end
  [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,P),[0 H],actual,odeset('RelTol',1e-11,'AbsTol',1e-14));actual=X(end,:)';bad=bad||max(blocknorm(actual-b.endCenter)-b.endRadius)>1e-8;z=b.endCenter;rad=b.endRadius;
 end
 ix={1:3,4:6,7:9,10:12,13:14,15:16};upper=norm(c.C*chart(z,c.p));for l=1:6,upper=upper+norm(c.C(:,ix{l}),2)*rad(l);end
 yes=safe&&upper<=c.R&&z(1)>rad(1)&&z(16)<-rad(5);npass=npass+yes;actualRatio=norm(c.C*chart(actual,c.p))/c.R;
 if yes,bad=bad||actualRatio>1+1e-6;end
 rows(end+1,:)={frac(j),safe,yes,upper/c.R,actualRatio,max(rad),max(vecnorm(diff(U,1,2)))};details{j}=U; %#ok<AGROW>
end
r=struct('passed',~bad&&npass>0,'scope','Finite certified candidate sequence into local invariant set; receding feasibility only if retained sequence and terminal backup law are available, exact state/model; no global optimization','terminalContainedCount',npass,'inputs',{details},'cases',cell2table(rows,'VariableNames',{'InitialFraction','IntervalSafe','TerminalContained','UpperRatio','ActualRatio','RadiusMax','InputChangeMax'}));
end

function a=adnum(v,i)
a=struct('v',v,'g',zeros(19,1),'H',zeros(19));if nargin>1,a.g(i)=1;end
end
function a=adplus(a,b)
a.v=a.v+b.v;a.g=a.g+b.g;a.H=a.H+b.H;
end
function a=adscale(a,k)
a.v=k*a.v;a.g=k*a.g;a.H=k*a.H;
end
function a=adminus(a,b),a=adplus(a,adscale(b,-1));end
function c=admul(a,b)
c=struct('v',a.v*b.v,'g',a.g*b.v+a.v*b.g,'H',a.H*b.v+a.v*b.H+a.g*b.g'+b.g*a.g');
end
function c=adsoft(a,e)
% Smooth lower bound of min(0,a), including exact gradient and Hessian.
r=hypot(a.v,e);p=.5*(1-a.v/r);q=-.5*e^2/r^3;
c=struct('v',.5*(a.v-r),'g',p*a.g,'H',p*a.H+q*(a.g*a.g'));
end
function a=advecplus(a,b),for j=1:numel(a),a{j}=adplus(a{j},b{j});end,end
function a=advecscale(a,k),for j=1:numel(a),a{j}=adscale(a{j},k);end,end
function a=advecmul(a,b)
for j=1:numel(a),if iscell(b),a{j}=admul(a{j},b{j});else,a{j}=admul(a{j},b);end,end
end
function a=adcross(x,y)
a={adminus(admul(x{2},y{3}),admul(x{3},y{2}));adminus(admul(x{3},y{1}),admul(x{1},y{3}));adminus(admul(x{1},y{2}),admul(x{2},y{1}))};
end
function a=addot(x,y),a=adnum(0);for j=1:numel(x),a=adplus(a,admul(x{j},y{j}));end,end
function a=adproj(n,x),a=adnum(0);for j=1:numel(x),a=adplus(a,adscale(x{j},n(j)));end,end
function X=adstate(x),X=cell(19,1);for j=1:19,X{j}=adnum(x(j),j);end,end
function b=adaxis(Q)
a=Q{1};x=Q{2};y=Q{3};z=Q{4};b={adscale(adplus(admul(x,z),admul(a,y)),2);adscale(adminus(admul(y,z),admul(a,x)),2);adplus(adminus(adminus(admul(a,a),admul(x,x)),admul(y,y)),admul(z,z))};
end
function [f,A,J]=admodel(X,u,P)
Q=X(1:4);w=X(5:7);p=X(8:10);v=X(11:13);q=X(14:16);wc=X(17:19); %#ok<NASGU>
b=adaxis(Q);qd=adcross(wc,q);wdc=advecscale(adcross(q,b),-u(1)/(P.m*P.cableL));
S=adminus(adscale(addot(q,b),u(1)),adscale(addot(qd,qd),P.m*P.cableL));al=advecscale(advecmul(q,S),1/(P.m+P.mL));al{1}=adplus(al{1},adnum(P.dstx));al{2}=adplus(al{2},adnum(P.dsty));al{3}=adplus(al{3},adnum(-P.gravity));
Qd=[{adscale(addot(Q(2:4),w),-.5)};advecscale(advecplus(advecmul(w,Q{1}),adcross(Q(2:4),w)),.5)];
Jw=w;for j=1:3,Jw{j}=adscale(w{j},P.J(j));end
wd=adcross(w,Jw);for j=1:3,wd{j}=adscale(adminus(adnum(u(j+1)),wd{j}),1/P.J(j));end
A=[Qd;wd;v;al;qd;wdc];f=cellfun(@(z)z.v,A);J=zeros(19);for j=1:19,J(j,:)=A{j}.g';end
end
function ctx=ic_context(x,P)
X=adstate(x);[f0,F0,J0]=admodel(X,zeros(4,1),P);[f20,F20,J20]=admodel(X,[20;0;0;0],P);q=X(14:16);wc=X(17:19);qd=F0(14:16);
ctx=struct('X',{X},'f0',f0,'f20',f20,'F0',{F0},'F20',{F20},'J0',J0,'J20',J20,'qd',{qd},'b3',{adaxis(X(1:4))},'qdd0',{advecplus(adcross(F0(17:19),q),adcross(wc,qd))},'qdd20',{advecplus(adcross(F20(17:19),q),adcross(wc,qd))});
end
function z=ic_smooth_plane(ctx,n,c,s,e,lam)
if nargin<6,lam=[2 4 8 16];end
% h=n'(pL-s*q)-c. Include either sphere or both ends of cable capsule.
X=ctx.X;b0=adminus(adproj(n,advecplus(X(8:10),advecscale(X(14:16),-s))),adnum(c));v=adproj(n,advecplus(X(11:13),advecscale(ctx.qd,-s)));b1=adplus(v,adscale(b0,lam(1)));
a0=adproj(n,advecplus(ctx.F0(11:13),advecscale(ctx.qdd0,-s)));a20=adproj(n,advecplus(ctx.F20(11:13),advecscale(ctx.qdd20,-s)));
t=adminus(a20,a0);st=adsoft(t,e(1));b2=adplus(adplus(a0,adplus(adscale(v,lam(1)),adscale(b1,lam(2)))),st);
% d/db2 wrt body omega is zero, so inf over torque has no effect at this stage.
d0=b2.g'*ctx.f0;d20=b2.g'*ctx.f20;g0=b2.H*ctx.f0+ctx.J0'*b2.g;g20=b2.H*ctx.f20+ctx.J20'*b2.g;
d=d20-d0;rad=hypot(d,e(2));ph=.5*(d-rad);dp=.5*(1-d/rad);
b3=d0+lam(3)*b2.v+ph;g3=g0+lam(3)*b2.g+dp*(g20-g0);
z=struct('b',[b0.v;b1.v;b2.v;b3],'g2',b2.g,'g3',g3,'b2Slack',min(0,t.v)-st.v,'b3Slack',min(0,d)-ph,'torqueStage2',norm(b2.g(5:7)));
end
function [A,b,lower,err,slack]=ic_joint(x,P,parts,e,lam)
if nargin<5,lam=[2 4 8 16];end
o=opts();G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(x,P,G,parts,o);ctx=ic_context(x,P);f=CBF_COMMON_MODEL(x,zeros(4,1),P);B=zeros(19,4);for j=1:4,u=zeros(4,1);u(j)=1;B(:,j)=CBF_COMMON_MODEL(x,u,P)-f;end
err=norm(f-ctx.f0,inf)+norm(CBF_COMMON_MODEL(x,[20;0;0;0],P)-ctx.f20,inf);A=zeros(0,4);b=zeros(0,1);lower=[];slack=[];
for k=1:numel(planes)
 pl=planes(k);switch pl.body,case 1,ss=P.cableL;radius=G.droneSafetyRadius;case 2,ss=[0,P.cableL];radius=G.cableSafetyRadius;case 3,ss=0;radius=G.loadSafetyRadius;end
 for s=ss
  cc=pl.n'*pl.c+pl.support+radius;z=ic_smooth_plane(ctx,pl.n,cc,s,e,lam);A(end+1,:)=z.g3'*B;b(end+1,1)=z.g3'*f+lam(4)*z.b(4);lower=[lower;z.b];slack=[slack;z.b2Slack;z.b3Slack];err=max(err,z.torqueStage2); %#ok<AGROW>
 end
end
% Raw-input body/cable energy CBFs, and instantaneous physical tension.
X=ctx.X;cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);bo=adminus(adminus(ctx.b3{3},adnum(cosd(o.bodyDeg))),adscale(addot(X(5:6),X(5:6)),o.bodyRatePenalty));ce=adminus(adminus(adscale(X{16},-1),adnum(cosd(o.cableDeg))),adscale(addot(ctx.qd,ctx.qd),cl));
A=[A;bo.g'*B;ce.g'*B];b=[b;bo.g'*f+4*bo.v;ce.g'*f+8*ce.v];lower=[lower;bo.v;ce.v];
qd=[ctx.qd{1}.v;ctx.qd{2}.v;ctx.qd{3}.v];b3=[ctx.b3{1}.v;ctx.b3{2}.v;ctx.b3{3}.v];M=P.m+P.mL;
A=[A;-P.mL/M*(x(14:16)'*b3),0,0,0];b=[b;P.mL/M*P.m*P.cableL*(qd'*qd)-o.tensionMin];
end
function [rho,u,flag]=joint_margin(A,b,lo,hi)
S=max(abs(lo),abs(hi));S=max(S,1e-9);sc=max(1,abs(b)+abs(A)*S);AA=A.*S';
[v,~,flag]=linprog([zeros(numel(lo),1);-1],[-AA./sc,ones(numel(b),1)],b./sc,[],[],[lo./S;-Inf],[hi./S;Inf],optimoptions('linprog','Display','none'));
rho=NaN;u=nan(numel(lo),1);if flag>0&&~isempty(v),rho=v(end);u=S.*v(1:end-1);end
end
function r=ic_smooth_test(P,H)
assert(exist('linprog','file')==2,'CBFMethod:OptimizationToolbox');e=[.02 .04];maxErr=0;minSlack=inf;maxDer=0;rows=cell(0,9);lo=[0;-1;-1;-1];hi=[20;1;1;1];o=opts();
for k=1:16
 x=sample(P,k);if k<=5,x=hover(P);x(11)=.2*(k-1);end
 parts=obs([1.25+.15*mod(k,3);0;2],.4);if k==1,parts=obs([4;0;3],.4);end
 ctx=ic_context(x,P);n=randn(3,1);n=n/norm(n);if k<=5,n=[-1;0;0];end;z=ic_smooth_plane(ctx,n,-1,.1,e);
 u=[(P.m+P.mL)*P.gravity;.2;-.1;.3];f=CBF_COMMON_MODEL(x,u,P);d=1e-6/(1+norm(f));zp=ic_smooth_plane(ic_context(x+d*f,P),n,-1,.1,e);zm=ic_smooth_plane(ic_context(x-d*f,P),n,-1,.1,e);err=abs((zp.b(4)-zm.b(4))/(2*d)-z.g3'*f)/(1+abs(z.g3'*f));maxDer=max(maxDer,err);
 [A,b,l,er,sl]=ic_joint(x,P,parts,e);maxErr=max(maxErr,er);minSlack=min(minSlack,min(sl));[rho,w,flag]=joint_margin(A,b,lo,hi);tube=false;
 if flag>0&&rho>=0&&min(l)>=0,q=research_tube(x,w,P,H,parts,o,zeros(6,1),false);tube=q.passed;end
 rows(end+1,:)={k,min(l),rho,flag,norm(w(2:4)),w(1),tube,err,min(sl)}; %#ok<AGROW>
end
r=struct('passed',maxErr<1e-8&&maxDer<1e-5&&minSlack>=-1e-10,'scope','Smooth conservative ICCBF recursion through b3, exact AD Hessian and affine raw-input row for all fixed-plane endpoints; angle/tension rows; LP pointwise only, no joint set invariance proof','maxModelError',maxErr,'maxDerivativeError',maxDer,'minSmoothSlack',minSlack,'cases',cell2table(rows,'VariableNames',{'Case','LowerMin','JointMargin','LPFlag','TorqueNorm','Thrust','PhysicalTubePass','DerivativeError','MinSmoothSlack'}));
end

function [H,g,k,e]=bs_chain_fixed(z,mu,lam)
% Gradient is consistently a column; exact identity dH+lam H=lam*h-e3/mu3*(h4-k3).
H=z(1);g=[1;0;0;0];Hess=zeros(4);kr=zeros(1,4);kc=0;e=zeros(3,1);D=[0 1 0 0;0 0 1 0;0 0 0 1;0 0 0 0];
for i=1:3
 er=-kr;er(i+1)=er(i+1)+1;ee=er*z-kc;e(i)=ee;gc=g-Hess*z;
 nr=kr*D+mu(i)*Hess(i,:)-lam/2*er;nc=mu(i)*gc(i)+lam/2*kc;
 H=H-ee^2/(2*mu(i));g=g-ee/mu(i)*er';Hess=Hess-er'*er/mu(i);kr=nr;kc=nc;
end
k=kr*z+kc;
end
function z=com_jet(x,T,w,P,n,offset)
J=CBF_REAL_D2T_JET(x,T,0,w(1),[w(2:3);0],P);X=J.stateTaylor;f=P.m/(P.m+P.mL);z=(n'*(X(8:10,:)-f*P.cableL*X(14:16,:)))'.*factorial((0:4)');z(1)=z(1)+offset;
end
function r=backstep_com_test(P,H)
% R2: exact relative-degree-4 COM normal chain, directionwise envelope.
% It avoids the rank-one load ROM by changing the geometric safe set.
% Check single-row backstepping identity AND joint finite actuator feasibility.
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;mu=[.25;1;4];lam=2;lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];rows=cell(0,9);err=0;der=0;o=opts();
for k=1:16
 x=sample(P,k);if k<=5,x=hover(P);x(11)=.2*(k-1);end
 parts=obs([1.7+.3*mod(k,3);0;2],.4);if k==1,parts=obs([4;0;3],.4);end
 planes=makeplanes(x,P,G,parts,o);A=zeros(0,3);b=[];hs=[];hc=[];
 for j=1:numel(planes)
  pl=planes(j);dd=directional_offset(pl.n,P,G,60);off=dd(pl.body)-pl.n'*pl.c-pl.support;
  zz=com_jet(x,mg,zeros(3,1),P,pl.n,off);[~,~,BF]=force_data(x,mg,P);a4=pl.n'*BF/(P.m+P.mL);
  [v,g,ks,e]=bs_chain_fixed(zz(1:4),mu,lam);dr=g'*zz(2:5)+lam*v;aa=g(4)*a4;
  w=[123;.3;-.4];act=com_jet(x,mg,w,P,pl.n,off);id=lam*zz(1)-e(3)/mu(3)*(act(5)-ks);err=max(err,abs(dr+aa*w-id)/(1+abs(id)));
  delta=1e-6/(1+norm(zz(2:5)));vp=bs_chain_fixed(zz(1:4)+delta*act(2:5),mu,lam);vm=bs_chain_fixed(zz(1:4)-delta*act(2:5),mu,lam);der=max(der,abs((vp-vm)/(2*delta)-g'*act(2:5))/(1+abs(g'*act(2:5))));
  A(end+1,:)=aa;b(end+1,1)=dr;hs(end+1,1)=v;hc(end+1,1)=zz(1); %#ok<AGROW>
 end
 % Add actual body instantaneous row and all cable Bernstein hold rows.
 a=struct('y',[x;mg;0],'P',P,'H',H,'tz',0,'lo',lo,'hi',hi,'wn',zeros(3,1),'o',o);
 br=CBF_REAL_D2T_ANGLE_ROWS('rows',a,zeros(3,1));cr=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a);
 [ta,tb,ti]=tension_row(x,mg,P,o);A=[A;br.A;cr.A;ta];b=[b;br.b;cr.b;tb];init=min([hs;br.lower;cr.B0;cr.psi0;ti]);[rho,w,flag]=joint_margin(A,b,lo,hi);tube=false;
 if flag>0&&rho>=0&&init>=0,q=poly_tube(x,mg,0,w,P,H,parts,o);tube=q.passed;end
 rows(end+1,:)={k,min(hc),min(hs),init,rho,flag,norm(w(2:3)),w(1),tube}; %#ok<AGROW>
end
r=struct('passed',err<1e-8&&der<1e-5,'scope','Exact Backstepping identity for fixed normal COM fourth-order chain; directional envelope and cone required; full angle rows plus geometric joint LP; final physical tube gate; finite tests not recursive feasibility; not original exact load-only ROM or DRD theorem','identityError',err,'derivativeError',der,'cases',cell2table(rows,'VariableNames',{'Case','GeometricMin','BackstepMin','InitialMin','JointMargin','LPFlag','TorqueNorm','ThrustDDot','PhysicalTubePass'}));
end

function out=poly_tube(x,T,Td,w,P,H,parts,o)
% Extend REV011 block tube to the actual quadratic-thrust profile.
% Use local exact polynomial extrema; include the variation of input itself.
N=o.substeps;dt=H/N;z=x;rad=zeros(6,1);G=CBF_COMMON_GEOMETRY(P);pl=makeplanes(z,P,G,parts,o);vmin=inf(numel(pl)+3,1);valid=true;
for i=1:N
 s=(i-1)*dt;u=[T+Td*s+.5*w(1)*s^2;w(2:3);0];tt=[s;s+dt];if w(1)~=0,j=-Td/w(1);if j>s&&j<s+dt,tt(end+1)=j;end,end
 ts=T+Td*tt+.5*w(1)*tt.^2;tl=min(ts);th=max(ts);if tl<0||th>20||any(abs(w(2:3))>1),valid=false;break;end
 dT=max(abs(ts-u(1)));df=[0;0;0;dT/(P.m+P.mL);0;dT/(P.m*P.cableL)];
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=rad+dt*(v+df)+1e-12;
 for k=1:18
  need=rad+dt*(v+df+variation(z,u,P,r))+1e-12;if all(r>=need),break;end;r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<rad+dt*(v+df+variation(z,u,P,r))+1e-12),valid=false;break;end
 g=gaps(z,r,u,P,G,pl,o);g(end)=g(end)-P.mL/(P.m+P.mL)*dT;vmin=min(vmin,g);
 rad=rad+dt*(variation(z,u,P,r)+df);zn=z+dt*f;zz=zn;if min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,valid=false;break;end;zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));rad=rad+blocknorm(zn-zz);z=zn;
end
out=struct('passed',valid&&all(vmin>=o.margin),'valid',valid,'minGap',min(vmin),'endCenter',z,'endRadius',rad,'intervalLower',vmin,'planes',{pl});
end

function r=ct_full_test(P,H)
% Both geometry designs, actual common geometry including endpoint-trimmed cable.
% All obstacle and ground rows, actual body/cable rows, tension via interval gate.
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];o=opts();op=struct('cableEnabled',true,'cableDeg',60,'cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',.1);sh=shift_shapes(P,G,op);S=[100; .42725;.57001];opt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,13);bad=false;
for k=1:12
 x=sample(P,k);if k<=4,x=hover(P);x(11)=.2*(k-1);end
 parts=obs([2+.3*mod(k,3);0;2],.4);if k==1,parts=obs([4;0;3],.4);end
 if k==5,x=hover(P);x(1:4)=[cosd(39/2);0;sind(39/2);0];end
 pl=makeplanes(x,P,G,parts,o);nom=[0;0;0];if k==5,nom(3)=1;end
 a=struct('y',[x;mg;0],'P',P,'H',H,'tz',0,'lo',lo,'hi',hi,'wn',nom,'o',o);br=CBF_REAL_D2T_ANGLE_ROWS('rows',a,zeros(3,1));cr=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a);
 for method=1:2
  A=zeros(numel(pl),3);b=zeros(numel(pl),1);lower=[];
  for j=1:numel(pl)
   pn=pl(j).n;offset=-pn'*pl(j).c-pl(j).support;
   if method==1
    ss=sh([2 1 3]);s=ss(pl(j).body);v=shape_jet(x,mg,0,zeros(3,1),P,pn,s)+offset*[1 2 8 64 1024];
    for l=1:3,w=zeros(3,1);w(l)=1;vv=shape_jet(x,mg,0,w,P,pn,s)+offset*[1 2 8 64 1024];A(j,l)=vv(5)-v(5);end
   else
    dd=directional_offset(pn,P,G,60);v=ct_rows(x,mg,0,zeros(3,1),P,pn,offset+dd(pl(j).body));[~,~,BF]=force_data(x,mg,P);A(j,:)=pn'*BF/(P.m+P.mL);
   end
   b(j)=v(5);lower=[lower;v(1:4)']; %#ok<AGROW>
  end
  [ta,tb,ti]=tension_row(x,mg,P,o);A=[A;br.A;cr.A;ta];b=[b;br.b;cr.b;tb];ini=min([lower;br.lower;cr.B0;cr.psi0;ti]);[rho,~,flag]=joint_margin(A,b,lo,hi);w=nan(3,1);qflag=NaN;tube=false;ex=NaN;minGap=NaN;ms=NaN;
  if flag>0&&rho>=0
   tm=tic;AS=A.*S';sca=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));[zz,~,qflag]=quadprog(2*eye(3),-2*nom./S,-AS./sca,b./sca,[],[],lo./S,hi./S,[],opt);ms=1000*toc(tm);
   if ~isempty(zz)&&all(isfinite(zz)),w=S.*zz;res=min(A*w+b);if res>=-1e-6
     z=poly_tube(x,mg,0,w,P,H,parts,o);tube=z.passed;minGap=z.minGap;
     if tube,[~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[mg+.5*w(1)*t^2;w(2:3);0],P),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));ex=max(blocknorm(X(end,:)'-z.endCenter)-z.endRadius);bad=bad||ex>1e-8;end
   end,end
  end
  rows(end+1,:)={k,method,ini,rho,flag,qflag,norm(w(2:3)),w(1),tube,minGap,ex,ms,min(A*w+b)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Joint fixed-plane geometric HOCBF, actual angle rows (body point and cable interval), normalized QP, quadratic-thrust interval proof of actual geometry/angles/tension; tension second-order row included, no HOCBF intersample stage proof or recursive feasibility','cases',cell2table(rows,'VariableNames',{'Case','Method1Shift2COM','InitialMin','JointMargin','LPFlag','QPFlag','TorqueNorm','ThrustDDot','PhysicalTubePass','TubeMin','EndErrorExcess','QPms','MinQPRow'}));
end

function v=tension_stages(x,T,w,P,o)
J=CBF_REAL_D2T_JET(x,T,0,w(1),[w(2:3);0],P);X=J.stateTaylor;Q=X(1:4,1:3);q=X(14:16,1:3);vQ=X(14:16,2:4).*[1 2 3];
b=axis_series(Q,3);s=zeros(1,3);r=zeros(1,3);
for j=1:3,a=conv(q(j,:),b(j,:));s=s+a(1:3);a=conv(vQ(j,:),vQ(j,:));r=r+a(1:3);end
s=conv(s,[T 0 .5*w(1)]);z=P.mL/(P.m+P.mL)*(P.m*P.cableL*r-s(1:3));z(1)=z(1)-o.tensionMin;v=zeros(3,1);v(1)=z(1);z=z(2:end).*(1:2)+2*z(1:end-1);v(2)=z(1);v(3)=z(2)+4*z(1);
end
function b=axis_series(Q,N)
a=Q(1,:);x=Q(2,:);y=Q(3,:);z=Q(4,:);b=[2*(conv(x,z)+conv(a,y));2*(conv(y,z)-conv(a,x));conv(a,a)-conv(x,x)-conv(y,y)+conv(z,z)];b=b(:,1:N);
end
function [A,b,ini]=tension_row(x,T,P,o)
v=tension_stages(x,T,zeros(3,1),P,o);A=zeros(1,3);for j=1:3,w=zeros(3,1);w(j)=1;q=tension_stages(x,T,w,P,o);A(j)=q(3)-v(3);end;b=v(3);ini=v(1:2);
end
function r=rom_tracking_test(P,H)
% R3a-inspired ROM + tracking CLF, R3b rectified intermediate stage.
% Exact COM normal chain, not a claim that raw-load DRD/ReCBF hypotheses hold.
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];o=opts();rows=cell(0,10);err=0;degErr=0;
% A_e + k/2 I stable, solve 2x2 Lyapunov by Kronecker system.
k=2;mu=1;d=mu/4+.01;Ae=[0 1;-16 -8];At=Ae+k/2*eye(2);L=kron(eye(2),At')+kron(At',eye(2));Pe=reshape(-L\reshape(eye(2),4,1),2,2);Pe=(Pe+Pe')/2;assert(min(eig(Pe))>0);
for i=1:12
 x=sample(P,i);if i<=5,x=hover(P);x(11)=.2*(i-1);end
 parts=obs([1.8+.2*mod(i,3);0;2],.4);if i==1,parts=obs([4;0;3],.4);end
 planes=makeplanes(x,P,G,parts,o);a=struct('y',[x;mg;0],'P',P,'H',H,'tz',0,'lo',lo,'hi',hi,'wn',zeros(3,1),'o',o);br=CBF_REAL_D2T_ANGLE_ROWS('rows',a,zeros(3,1));cr=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a);[ta,tb,ti]=tension_row(x,mg,P,o);
 for mode=1:2
  A=[br.A;cr.A;ta];b=[br.b;cr.b;tb];ini=[br.lower;cr.B0;cr.psi0;ti];hs=[];deg=0;
  for j=1:numel(planes)
   pl=planes(j);dd=directional_offset(pl.n,P,G,60);off=dd(pl.body)-pl.n'*pl.c-pl.support;z=com_jet(x,mg,zeros(3,1),P,pl.n,off);[~,~,BF]=force_data(x,mg,P);a4=pl.n'*BF/(P.m+P.mL);
   if mode==1
    [V,g,e,snap]=rom_H(z(1:4),Pe,mu,k,d,Ae);last=g'*z(2:5)+k*V;row=g(4)*a4;ini=[ini;z(1);V];
    s=z(2:5);s(4)=snap;val=g'*s+k*V;expected=d+e(1)+(e'*e)/mu;err=max(err,abs(val-expected)/(1+abs(expected)));degErr=max(degErr,max(0,expected-val-1e-8));
   else
    [V,g,h12]=rect_H(z(1:4));last=g'*z(2:5)+8*V;row=g(4)*a4;ini=[ini;h12(1:2);V];
    if h12(4)>=0&&V>=0,degErr=max(degErr,max(0,-last));deg=deg+1;end
   end
   A(end+1,:)=row;b(end+1,1)=last;hs(end+1,1)=V; %#ok<AGROW>
  end
  [rho,w,flag]=joint_margin(A,b,lo,hi);tube=false;if flag>0&&rho>=0&&min(ini)>=0,q=poly_tube(x,mg,0,w,P,H,parts,o);tube=q.passed;end
  rows(end+1,:)={i,mode,min(ini),min(hs),rho,flag,norm(w(2:3)),w(1),deg,tube}; %#ok<AGROW>
 end
end
r=struct('passed',err<1e-8&&degErr<1e-7,'scope','ROM+CLF and rectified h2 on COM chain; exact row identities and joint pointwise feasibility incl angle and tension; not full original DRD/ReCBF theorem or global guarantee','identityError',err,'degenerateViolation',degErr,'cases',cell2table(rows,'VariableNames',{'Case','Mode1ROM2Rect','InitialMin','BarrierMin','JointMargin','LPFlag','TorqueNorm','ThrustDDot','InactiveRectRows','PhysicalTubePass'}));
end
function [H,g,e,snap]=rom_H(z,P,mu,k,d,Ae)
% h1=hdot+2h, virtual acceleration a_s=-2hdot-k*h1+d.
% e1=hddot-a_s, e2=hjerk-d(a_s)/dt. Tracking CLF on both.
hr=[2 1 0 0];ar=[-2*k,-2-k,0,0];D=diag(ones(3,1),1);adr=ar*D;E=[0 0 1 0;0 0 0 1]-[ar;adr];e=E*z-[d;0];H=hr*z-e'*P*e/mu;g=hr'-2*E'*P*e/mu;snap=adr*D*z+Ae(2,:)*e;
end
function [H,g,h]=rect_H(z)
% h1=(D+2)h, h2=(D+4)h1, h3=(D+8)h2.
% ReLU-square activation of negative h3. H>=0 implies h2>=0.
% In inactive region Hdot+8H=h3>=0; in active region input row from h3.
R=[1 0 0 0;2 1 0 0;8 6 1 0;64 56 14 1];h=R*z;v=min(0,h(4));c=.005;H=h(3)-c*v^2;g=R(3,:)'-2*c*v*R(4,:)';
end

function [v,n]=normal_series(x,N)
% x is a vector-valued ordinary Taylor series, return its unit direction and norm.
a=zeros(1,2*N-1);for j=1:size(x,1),a=a+conv(x(j,1:N),x(j,1:N));end
n=zeros(1,N);n(1)=sqrt(a(1));assert(n(1)>1e-10);for k=2:N,n(k)=(a(k)-sum(n(2:k-1).*n(k-1:-1:2)))/(2*n(1));end
v=zeros(size(x,1),N);for k=1:N,v(:,k)=(x(:,k)-v(:,1:k-1)*n(k:-1:2)')/n(1);end
end
function c=cross_series(a,b,N)
c=zeros(3,N);for k=1:N,for j=1:k,c(:,k)=c(:,k)+cross(a(:,j),b(:,k-j+1));end,end
end
function [x,u,z]=flat_reconstruct(t,P,amp)
% Analytic smooth flat output and constant heading, exact Taylor algebra.
% q through order4; F/R through order2; T,Tdot,Tddot and physical torque.
A=amp*[.25;.18;.08];om=[1.2;.8;.9];phase=[.2;.6;1.1];D=zeros(3,7);for j=0:6,D(:,j+1)=A.*om.^j.*sin(om*t+phase+j*pi/2);end;D(:,1)=D(:,1)+[0;0;2];
acc=D(:,3:7)./factorial(0:4);acc(:,1)=acc(:,1)+[0;0;P.gravity];[qq,eta]=normal_series(-acc,5);M=P.m+P.mL;F=M*acc(:,1:3)-P.m*P.cableL*qq(:,3:5).*[2 6 12];[b3,T]=normal_series(F,3);hd=[[1;0;0],zeros(3,2)];[b2,~]=normal_series(cross_series(b3,hd,3),3);b1=cross_series(b2,b3,3);R=[b1(:,1),b2(:,1),b3(:,1)];Rd=[b1(:,2),b2(:,2),b3(:,2)];Rdd=2*[b1(:,3),b2(:,3),b3(:,3)];W=R'*Rd;Wd=Rd'*Rd+R'*Rdd;om=[W(3,2);W(1,3);W(2,1)];omd=[Wd(3,2);Wd(1,3);Wd(2,1)];tau=P.J.*omd+cross(om,P.J.*om);
a=.5*sqrt(1+trace(R));Q=[a;(R(3,2)-R(2,3))/(4*a);(R(1,3)-R(3,1))/(4*a);(R(2,1)-R(1,2))/(4*a)];q=qq(:,1);qd=qq(:,2);wc=cross(q,qd);
x=[Q;om;D(:,1);D(:,2);q;wc];u=[T(1);tau];z=struct('D',D,'T',T,'eta',eta,'q',qq,'F',F,'R',R,'omd',omd);
end
function r=flat_tension_test(P)
rows=cell(0,9);err=0;jeterr=0;minsv=inf;recon6=0;minD=inf;
for amp=[.5 1 2]
 for t=0:.25:1
  [x,u,z]=flat_reconstruct(t,P,amp);d=1e-5;xp=flat_reconstruct(t+d,P,amp);xm=flat_reconstruct(t-d,P,amp);f=CBF_COMMON_MODEL(x,u,P);e=norm((xp-xm)/(2*d)-f,inf)/(1+norm(f,inf));err=max(err,e);
  J=CBF_REAL_D2T_JET(x,u(1),z.T(2),2*z.T(3),u(2:4),P);ej=norm(J.stateTaylor(8:10,:).*factorial(0:4)-z.D(:,1:5),inf);jeterr=max(jeterr,ej);
  q=z.q(:,1);eta=z.eta(1);[~,~,~,b3,Bt]=force_data(x,u(1),P);den=q'*b3;C=-u(1)/(P.m*P.cableL)*(eye(3)-b3*q'/den)*Bt;A=[-q,-eta*C];sv=min(svd(A));minsv=min(minsv,sv);minD=min(minD,abs(den));
  six=zeros(3,1);for j=0:4,six=six-24*z.eta(j+1)*z.q(:,5-j);end % binomial*factorials = 4!
  ee=norm(six-z.D(:,7),inf);recon6=max(recon6,ee);
  rows(end+1,:)={amp,t,u(1),norm(u(2:4)),eta*P.mL,den,sv,e,ee}; %#ok<AGROW>
 end
end
r=struct('passed',err<1e-6&&jeterr<1e-8&&recon6<1e-8&&minsv>0&&minD>0,'scope','Actual smooth flat trajectory reconstruction through sixth derivative and physical torque, exact common model and D2T jet checks; tension sixth identity and rank, not full tension or flatness safety filter','modelError',err,'jetError',jeterr,'sixthError',recon6,'cases',cell2table(rows,'VariableNames',{'Amplitude','Time','Thrust','TorqueNorm','Tension','Denominator','Tension6MinSingular','ModelError','SixthError'}));
end

function r=local_filter_test(P,H)
% R5+R6: nonempty certified input polytope for every state in the local set.
% A single QP; backup feedback is an existence witness, not a runtime switch.
% Certificate is intentionally LOCAL, fixed center/static environment.
c=improved_local_set(P,H,[0;0;2]);assert(c.passed);R=c.R;U=c.inputFactors*R;assert(all(U>0));
ix={1:3,4:6,7:9,10:12,13:14,15:16};D=H*expm(abs(c.A)*H)*abs(c.B);G=zeros(6,4);for i=1:6,for j=1:4,G(i,j)=norm(D(ix{i},j));end,end
Ge=vecnorm(c.C*c.Bd,2,1);G=G.*U';Ge=Ge.*U';weight=([.1;1;1;1].*U).^2;weight=weight/max(weight);Q=diag(weight);
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-11);rows=cell(0,11);bad=false;completed=0;
for k=1:8
 z0=randn(16,1);z0=c.C\(z0/norm(z0))*R*(.1+.1*k);x=unchart(z0,c.p);
 for j=1:4
  z=chart(x,c.p);s=norm(c.C*z);vb=c.K*z./U;
  % First-exit tube and terminal norm budgets for any actual control in
  % the certified amplitude box, using the same nonlinear block estimates.
  m=c.blockFactors*R-c.linearBlock*s-c.blockGain*R^2;
  me=R-norm(c.C*(c.Ad+c.Bd*c.K)*z)-c.endpointGain*R^2;
  if min([m;me])<=0||s>R*(1+1e-9)||max(abs(vb))>1+1e-9,bad=true;break;end
  AA=[eye(4),-eye(4);-eye(4),-eye(4);zeros(6,4),G;zeros(1,4),Ge];bb=[vb;-vb;m-1e-9*R;me-1e-9*R];sc=max(max(abs(AA),[],2),abs(bb));sc=max(sc,1e-12);AA=AA./sc;bb=bb./sc;
  % Physical full box plus the certified amplitude inequalities |v|<=1.
  vl=max(-1,([0;-1;-1;-1]-c.u0)./U);vh=min(1,([20;1;1;1]-c.u0)./U);
  nom=c.u0+[.3*sin(j);.2*cos(k+j);.3*sin(k-j);.1];vn=(nom-c.u0)./U;
  tm=tic;[y,~,flag]=quadprog(blkdiag(2*Q,zeros(4)),[-2*Q*vn;zeros(4,1)],AA,bb,[],[],[vl;zeros(4,1)],[vh;2*ones(4,1)],[],qopt);ms=1000*toc(tm);
  if isempty(y)||any(~isfinite(y)),rows(end+1,:)={k,j,s/R,false,flag,ms,NaN,NaN,NaN,NaN,NaN};bad=true;break;end
  v=min(vh,max(vl,y(1:4)));u=c.u0+U.*v;dv=abs(v-vb);block=m-G*dv;term=me-Ge*dv;valid=all(u>=[0;-1;-1;-1]&u<=[20;1;1;1])&&all(abs(v)<=1)&&min(block)>=0&&term>=0;
  if ~valid,rows(end+1,:)={k,j,s/R,false,flag,ms,min(block),term,NaN,NaN,norm(u-nom)};bad=true;break;end
  [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-14));ex=-inf;
  for l=1:size(X,1),zz=chart(X(l,:)',c.p);b=[norm(zz(1:3));norm(zz(4:6));norm(zz(7:9));norm(zz(10:12));norm(zz(13:14));norm(zz(15:16))];ex=max(ex,max(b-c.blockFactors*R));end
  x=X(end,:)';ratio=norm(c.C*chart(x,c.p))/R;bad=bad||ratio>1+1e-6||ex>1e-9;completed=completed+1;
  rows(end+1,:)={k,j,s/R,true,flag,ms,min(block),term,ratio,ex,norm(u-nom)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&completed==32,'scope','Local sampled invariant-set safety filter: single convex QP, analytic block tube and endpoint contraction, backup witness proves nonempty local certified input subset; conditional exact model/real arithmetic; numeric tolerance not directed rounding; no global recovery','completed',completed,'set',c,'cases',cell2table(rows,'VariableNames',{'Case','Step','InitialRatio','CertificatePassed','QPFlag','QPms','BlockReserve','TerminalReserve','EndRatio','ODEBlockExcess','NominalCorrection'}));
end

function r=dt_period_sweep_test(P)
% Native finite-step safety filter: comparison of interval safety alone and
% exponential endpoint decay, for several actual sample durations. Rebuild
% all bounds with H; one horizon is not multiple identical inputs.
Hs=[.005 .01 .025 .05 .1];mg=(P.m+P.mL)*P.gravity;xf=hover(P);xt=xf;xt(1:4)=[cosd(39/2);0;sind(39/2);0];xc=xf;xc(11)=1.5;
sc={'hover',xf,[mg;0;0;0],obs([4;0;3],.4);'tilt',xt,[mg;0;1;0],obs([4;0;3],.4);'zero_thrust',xf,zeros(4,1),obs([4;0;3],.4);'approach',xc,[mg;0;0;0],obs([.98;0;2],.4)};
rows=cell(0,13);bad=false;count=0;
for H=Hs
 for k=1:size(sc,1)
  x=sc{k,2};u0=sc{k,3};parts=sc{k,4};o=opts();o.substeps=max(4,ceil(H/(.025/12)));
  for decay=[false true]
   [u,b,ms,nev]=dt_candidate15(x,u0,P,H,parts,o,decay);
   ok=~isempty(u);odeex=NaN;cor=NaN;mi=NaN;terminal=NaN;
   if ok
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));
    odeex=max(blocknorm(X(end,:)'-b.endCenter)-b.endRadius);mi=min(b.intervalLower);terminal=min(b.terminalLower-b.terminalTarget);cor=norm(u-u0);
    bad=bad||~b.passed||odeex>1e-8;count=count+1;
   end
   rows(end+1,:)={H,sc{k,1},decay,o.substeps,ok,ms,nev,cor,mi,terminal,odeex,exp(-o.decay*H),~decay}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&count>0,'scope','Native ZOH discrete interval and optional endpoint decay. Full physical input box; one finite-difference QP and verified candidates, no recursive claim. Sweep fixed periods, not variable-step guarantee. Failure is not proof of infeasibility.','cases',cell2table(rows,'VariableNames',{'Dt','Case','DecayRequired','Substeps','CandidateCertified','SearchMs','Evaluations','Correction','IntervalMin','TerminalReserve','ODEEndExcess','DecayFactor','NoDecay'}));
end

function [u,b,ms,nev]=dt_candidate15(x,u0,P,H,parts,o,decay)
% One QP candidate proposal. All accepted controls use the same nonlinear
% interval certificate. Do not add feasibility restrictions on input search.
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);W=diag([4 1 1 1]);nom=u0./S;
f=@(z)research_tube(x,S.*z,P,H,parts,o,zeros(6,1),decay);z=min(hi,max(lo,nom));tm=tic;b=f(z);nev=1;u=[];
if b.passed,u=S.*z;ms=1000*toc(tm);return;end
% Try one joint QP from local residual sensitivities; never treat affine
% surrogate or slack as certificate. Exact candidate is checked separately.
J=zeros(numel(b.residual),4);
for j=1:4
 y=z;step=1e-4;if y(j)+step>hi(j),step=-step;end;y(j)=y(j)+step;d=f(y);nev=nev+1;J(:,j)=(d.residual-b.residual)/step;
end
sca=max(1e-5,max(abs([J,b.residual]),[],2));AA=J./sca;cc=(b.residual-J*z)./sca;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
[y,~,flag]=quadprog(blkdiag(2*W,2e3),[-2*W*nom;1e3],[-AA,-ones(size(AA,1),1)],cc,[],[],[lo;0],[hi;Inf],[],qopt);
if flag>0&&~isempty(y)&&all(isfinite(y))
 z=min(hi,max(lo,y(1:4)));d=f(z);nev=nev+1;if d.passed,u=S.*z;b=d;ms=1000*toc(tm);return;end
end
% Deterministic candidate witnesses; these do not exhaust the input box.
mg=(P.m+P.mL)*P.gravity;seeds=[[mg;0;0;0],[mg;0;-1;0],[mg;-1;0;0],[max(.5,u0(1));0;0;0]]./S;
best=inf;for j=1:size(seeds,2)
 z=min(hi,max(lo,seeds(:,j)));d=f(z);nev=nev+1;cost=(z-nom)'*W*(z-nom);
 if d.passed&&cost<best,u=S.*z;b=d;best=cost;end
end
ms=1000*toc(tm);
end

function r=dt_grazing_test(P)
% Exact nonlinear plant solution at upright equilibrium thrust and nonzero
% constant horizontal velocity. A sphere can be grazed between samples even
% if true Euclidean gaps at BOTH endpoints are positive.
Hs=[.005 .01 .025 .05 .1];mg=(P.m+P.mL)*P.gravity;G=CBF_COMMON_GEOMETRY(P);rad=G.loadSafetyRadius+.4;v=1.5;rows=cell(0,9);bad=false;
for H=Hs
 d=v*H/2;y=sqrt(rad^2-d^2/2);x=hover(P);x(8:10)=[-d;y;2];x(11)=v;u=[mg;0;0;0];parts=obs([0;0;2],.4);
 t=[0 H/2 H];exact=[hypot(d,y)-rad;y-rad;hypot(d,y)-rad];
 [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),t,x,odeset('RelTol',1e-12,'AbsTol',1e-14));actual=sqrt(sum((X(:,8:10)-[0 0 2]).^2,2))-rad;err=max(abs(actual-exact));
 o=opts();o.substeps=max(4,ceil(H/(.025/12)));b=research_tube(x,u,P,H,parts,o,zeros(6,1),false);
 bad=bad||exact(1)<=0||exact(2)>=0||exact(3)<=0||err>1e-9||b.passed;
 rows(end+1,:)={H,v,exact(1),exact(2),exact(3),err,b.passed,b.tubeValid,min(b.intervalLower)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact physical hover-thrust constant-velocity trajectory: endpoint-safe yet interior collision of safety spheres for each H. Numerical ODE cross-check; whole-interval gate must reject. Not an actuator-limit violation.','cases',cell2table(rows,'VariableNames',{'Dt','Speed','InitialGap','MidGap','FinalGap','ODEError','TubeAccepted','TubeValid','TubeMin'}));
end

function [yes,ratio,margin,p]=translated_terminal15(z,rad,c,P,parts,o,pFixed)
% Translation invariance of physical dynamics. Each fixed center defines
% the SAME certified local dynamics and amplitude bounds. Only physical
% clearance depends on the center. For the union, choose a least-squares
% center; do not translate the state or reset physical velocity.
if nargin<7||isempty(pFixed)
 base=chart(z,c.p);delta=c.C(:,7:9)\(c.C*base);p=c.p+delta;
else,p=pFixed(:);end
ix={1:3,4:6,7:9,10:12,13:14,15:16};upper=norm(c.C*chart(z,p));
for j=1:6,upper=upper+norm(c.C(:,ix{j}),2)*rad(j);end
ratio=upper/c.R;
% Full-state deviations from hover for all trajectories in local terminal
% tube. Quaternion/cable chart valid within .5; factors 2 cover conversion.
k=c.blockFactors*c.R;rr=k;rr([1 5 6])=2*rr([1 5 6]);
xc=hover(P);xc(8:10)=p;G=CBF_COMMON_GEOMETRY(P);planes=makeplanes(xc,P,G,parts,o);Tlo=c.u0(1)-c.inputFactors(1)*c.R;
% For positive thrust and negative upper q'b3, tension lower increases in T.
Dupper=-1+rr(5)+2*rr(1);g=gaps(xc,rr,[Tlo;0;0;0],P,G,planes,o);margin=min(g);
chartOK=z(1)>rad(1)&&z(16)<-rad(5);yes=c.passed&&chartOK&&ratio<=1&&margin>o.margin&&Tlo>0&&Dupper<0;
end

function [ok,centers,radii,margin]=plan_tube15(x,U,P,H,parts,o)
N=size(U,2);centers=zeros(19,N+1);radii=zeros(6,N+1);centers(:,1)=x;ok=true;margin=inf;
for j=1:N
 b=research_tube(centers(:,j),U(:,j),P,H,parts,o,radii(:,j),false);
 if ~b.tubeValid||~b.passed,ok=false;return;end
 centers(:,j+1)=b.endCenter;radii(:,j+1)=b.endRadius;margin=min(margin,min(b.intervalLower));
end
end

function r=dt_predecessor_test(P)
% Construct witnesses in finite-step predecessor of translated invariant
% terminal family. Backward integration only selects test states; the
% certificate is computed forward independently. No claim of maximal set.
Hs=[.01 .025 .05];rows=cell(0,14);bad=false;certCount=0;outsideCount=0;
for H=Hs
 c=improved_local_set(P,H,[0;0;2]);if ~c.passed,error('CBFMethod:LocalCertificate','No certified local terminal at H=%g',H);end
 o=opts();o.substeps=max(48,ceil(H/.00025));parts=obs([4;0;3],.4);N=3;mg=c.u0(1);
 for mode=1:2
  p=[.4;-.2;2];xf=hover(P);xf(8:10)=p;
  U=repmat(c.u0,1,N);U(1,:)=mg+[.12 .08 -.04];if mode==2,U(2:3,:)=[.004 .003 -.001;-.002 .001 .002];end
  % Exact plant flow backwards to generate a nontrivial test state.
  x=xf;for j=N:-1:1,[~,X]=ode45(@(~,y)-CBF_COMMON_MODEL(y,U(:,j),P),[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-14));x=X(end,:)';end
  x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
  [initialIn,initialRatio]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);fixedRatio=norm(c.C*chart(x,c.p))/c.R;
  [ok,centers,radii,minGap]=plan_tube15(x,U,P,H,parts,o);term=false;ratio=NaN;envMargin=NaN;shiftOK=false;odeex=NaN;fixedEnd=NaN;shifts=0;
  if ok
   [term,ratio,envMargin,pterm]=translated_terminal15(centers(:,end),radii(:,end),c,P,parts,o,[]);
   fixedEnd=norm(c.C*chart(centers(:,end),c.p))/c.R;
   if term
    certCount=certCount+1;outsideCount=outsideCount+(initialRatio>1);actual=x;odeex=-inf;shiftOK=true;
    % At each actual sample, check membership of retained certified tube.
    % The old suffix is still a valid existential witness for that state;
    % terminal center stays fixed. Do not discard the suffix on a new search failure.
    for j=1:N
     [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,U(:,j),P),[0 H],actual,odeset('RelTol',1e-12,'AbsTol',1e-14));actual=X(end,:)';ex=max(blocknorm(actual-centers(:,j+1))-radii(:,j+1));odeex=max(odeex,ex);
     shiftOK=shiftOK&&ex<=1e-8;shifts=shifts+1;
    end
    [actualTerm,actualRatio]=translated_terminal15(actual,zeros(6,1),c,P,parts,o,pterm);shiftOK=shiftOK&&actualTerm&&actualRatio<=1;bad=bad||~shiftOK;
   end
  end
  rows(end+1,:)={H,mode,initialIn,initialRatio,fixedRatio,ok,term,ratio,fixedEnd,minGap,envMargin,shiftOK,odeex,shifts}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&certCount>0&&outsideCount>0,'scope','Finite-horizon native discrete predecessor witnesses with translated terminal ellipsoid family and exact-model interval certificates. Backward ODE selects test states, not proof. Certified suffix retained; no global optimizer, no maximal predecessor. At least one witness outside initial terminal union required.','cases',cell2table(rows,'VariableNames',{'Dt','Mode1Vertical2Torque','InitialTerminalIn','InitialBestMetricRatio','InitialFixedMetricRatio','AllSegmentsSafe','TerminalIn','TerminalMetricUpperRatio','FixedCenterEndRatio','MinIntervalGap','TerminalPhysicalMargin','RetainedSuffixValidated','ODEEndExcess','StepsValidated'}));
end

function r=dt_invariant_period_test(P)
Hs=[.005 .01 .025 .05 .1];rows=cell(0,8);bad=false;npass=0;
for H=Hs
 for mL=[.01 .14 .30]
  Q=P;Q.mL=mL;c=improved_local_set(Q,H,[0;0;2]);worst=0;ex=-inf;
  if c.passed
   npass=npass+1;for j=1:8
    z=randn(16,1);z=c.C\(z/norm(z))*c.R;u=c.u0+c.K*z;
    [~,X]=ode45(@(~,x)CBF_COMMON_MODEL(x,u,Q),linspace(0,H,11),unchart(z,c.p),odeset('RelTol',1e-11,'AbsTol',1e-14));
    worst=max(worst,norm(c.C*chart(X(end,:)',c.p))/c.R);
    for l=1:size(X,1),a=chart(X(l,:)',c.p);b=[norm(a(1:3));norm(a(4:6));norm(a(7:9));norm(a(10:12));norm(a(13:14));norm(a(15:16))];ex=max(ex,max(b-c.R*c.blockFactors));end
   end
   bad=bad||worst>c.contractionBound+1e-6||ex>1e-8;
  end
  rows(end+1,:)={H,mL,c.passed,c.positionRadius,c.R,c.contractionBound,worst,ex}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&npass>0,'scope','Recompute sampled nonlinear local invariant sets and feedback for each H and mass, independently verify ODE. Not a common set for arbitrary switching H. Report failed certificates rather than assuming one period transfers.','cases',cell2table(rows,'VariableNames',{'Dt','LoadMass','LocalSetCertified','PositionOuterM','MetricRadius','ContractionUpper','ODEMaxRatio','BlockExcess'}));
end

function r=dt_input_authority_test(P)
% Exact ZOH of the *linearization* at vertical hover, not a global plant
% approximation used for safety. Independently compute exponential series.
[A,B]=hover_linear(P);bad=false;rows=cell(0,9);Hlist=[.005 .01 .025 .05 .1];C=zeros(3,16);C(:,7:9)=eye(3);
D=B(:,2:3);for k=0:4,bad=bad||norm(C(1:2,:)*D,'fro')>1e-10;D=A*D;end
lead=C(1:2,:)*D/factorial(6);bad=bad||rank(lead)~=2;
for H=Hlist
 E=expm([A B;zeros(4,20)]*H);F=E(1:16,17:20);term=H*B;F2=term;
 for k=1:40,term=H*A*term/(k+1);F2=F2+term;end
 X=C*F;Y=C*F2;d=X(1:2,2:3);s=svd(d);err=norm(X-Y,'fro')/max(norm(Y,'fro'),eps);herr=norm(d-Y(1:2,2:3),'fro')/max(norm(Y(1:2,2:3),'fro'),realmin);
 le=norm(d-H^6*lead,'fro')/max(norm(H^6*lead,'fro'),realmin);zerr=abs(X(3,1)-H^2/(2*(P.m+P.mL)));
 bad=bad||err>1e-10||herr>1e-6||s(2)<=0||zerr>1e-12;
 rows(end+1,:)={H,X(3,1),s(1),s(2),s(2)/abs(X(3,1)),le,err,herr,zerr}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact ZOH linearization at upright hover: vertical thrust sensitivity O(H^2), horizontal torque sensitivity O(H^6), series/expm cross-check. Local sensitivity only, not global rank, physical finite-amplitude reachability, or safety certificate.','cases',cell2table(rows,'VariableNames',{'Dt','VerticalPerN','HorizontalMaxPerNm','HorizontalMinPerNm','RawSensitivityRatio','LeadingTermRelativeError','ExpmRelativeError','HorizontalExpmRelativeError','VerticalError'}));
end


function sc=common_cases16(P)
% Identical deterministic scenarios for every method; static environment.
x=hover(P);mg=(P.m+P.mL)*P.gravity;u=[mg;0;0;0];far=obs([4;0;3],.4);
a=x;a(11)=.6;b=x;b(1:4)=[cosd(39/2);0;sind(39/2);0];
c=x;c(14:16)=[sind(50);0;-cosd(50)];c(17:19)=[0;-.55;0];
d=x;d(10)=.60;d(13)=-.15;e=x;e(11)=1.5;
f=x;f(5:7)=[.25;-.35;0];f(11:13)=[.2;-.1;0];f(14:16)=[sind(15);0;-cosd(15)];f(17:19)=[0;.2;0];
sc={'hover',x,u,far;'side_approach',a,u,obs([1.9;0;2],.4); ...
 'body_tilt',b,[mg;0;1;0],far;'cable_swing',c,u,far; ...
 'ground_approach',d,u,far;'zero_thrust',x,zeros(4,1),far; ...
 'multi_obstacles',f,[mg;.4;-.3;.2],[obs([2.4;0;2],.4),obs([0;-2.4;3],.4)]; ...
 'late_load_approach',e,u,obs([.98;0;2],.4)};
end

function v=group_min16(g,planes)
% Order: obstacle drone/cable/load, ground drone/cable/load, body/cable angle, tension.
v=NaN(1,9);if isempty(g)||numel(g)~=numel(planes)+3,return;end
for j=1:6
 mask=false(numel(planes),1);
 for k=1:numel(planes),p=planes(k);mask(k)=p.body==mod(j-1,3)+1 && (startsWith(p.name,'GROUND')==(j>3));end
 if any(mask),v(j)=min(g(find(mask)));end %#ok<FNDSB>
end
v(7:9)=g(end-2:end)';
end

function [A,b,l,ident]=ct_method16(x,T,P,H,parts,o,mode,nom,lo,hi)
% Fixed normals for a sample. Cable capsule is enforced using both endpoints
% for SHIFT. COM bounds are valid only while the configured cone is safe.
G=CBF_COMMON_GEOMETRY(P);pl=makeplanes(x,P,G,parts,o);A=[];b=[];l=[];ident=0;
[~,~,BF]=force_data(x,T,P);k=2;mu=1;d=mu/4+.01;Ae=[0 1;-16 -8];At=Ae+k/2*eye(2);Pe=reshape(-(kron(eye(2),At')+kron(At',eye(2)))\reshape(eye(2),4,1),2,2);Pe=(Pe+Pe')/2;
for j=1:numel(pl)
 p=pl(j);off=-p.n'*p.c-p.support;
 if strcmp(mode,'SHIFT_CT')
  switch p.body
   case 1,sh=shift_shapes_mk('DRONE',1,G.droneSafetyRadius,G.droneSafetyRadius,'',zeros(3,1));
   case 2,sh=[shift_shapes_mk('CABLE_END',0,G.cableSafetyRadius,G.cableSafetyRadius,'',zeros(3,1)),shift_shapes_mk('CABLE_END',1,G.cableSafetyRadius,G.cableSafetyRadius,'',zeros(3,1))];
   case 3,r=G.loadSafetyRadius;s=.1;sh=shift_shapes_mk('LOAD',s/P.cableL,sqrt(r*(r+s)),r+s,'',zeros(3,1));
  end
  for z=sh
   q=shape_jet(x,T,0,zeros(3,1),P,p.n,z)+off*[1 2 8 64 1024];aa=zeros(1,3);
   for a=1:3,w=zeros(3,1);w(a)=1;v=shape_jet(x,T,0,w,P,p.n,z)+off*[1 2 8 64 1024];aa(a)=v(5)-q(5);end
   A=[A;aa];b=[b;q(5)];l=[l;q(1:4)']; %#ok<AGROW>
  end
 else
  dd=directional_offset(p.n,P,G,o.cableDeg);z=com_jet(x,T,zeros(3,1),P,p.n,off+dd(p.body));a4=p.n'*BF/(P.m+P.mL);
  switch mode
   case 'COM_CT',v=ct_rows(x,T,0,zeros(3,1),P,p.n,off+dd(p.body));aa=a4;bb=v(5);ll=v(1:4)';
   case 'BACKSTEP_CT',[v,g]=bs_chain_fixed(z(1:4),[.25;1;4],2);aa=g(4)*a4;bb=g'*z(2:5)+2*v;ll=[z(1);v];
   case 'ROM_ACT_CT',[v,g,e,snap]=rom_activated16(z(1:4),Pe,mu,k,d,Ae);ss=z(2:5);ss(4)=snap;ident=max(ident,max(0,d+e(1)+e'*e/mu-(g'*ss+k*v)));aa=g(4)*a4;bb=g'*z(2:5)+k*v;ll=[z(1);v];
   case 'RECT_CT',[v,g,hh]=rect_H(z(1:4));aa=g(4)*a4;bb=g'*z(2:5)+8*v;ll=[hh(1:2);v];
   otherwise,error('CBFMethod:Mode','Unknown CT method');
  end
  A=[A;aa];b=[b;bb];l=[l;ll]; %#ok<AGROW>
 end
end
a=struct('y',[x;T;0],'P',P,'H',H,'tz',0,'lo',lo,'hi',hi,'wn',nom,'o',o);br=CBF_REAL_D2T_ANGLE_ROWS('rows',a,zeros(3,1));cr=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a);[ta,tb,ti]=tension_row(x,T,P,o);A=[A;br.A;cr.A;ta];b=[b;br.b;cr.b;tb];l=[l;br.lower;cr.B0;cr.psi0;ti];
end

function [u,flag,rho]=joint_qp16(A,b,lo,hi,nom,S)
u=[];[rho,~,lf]=joint_margin(A,b,lo,hi);flag=lf;if lf<=0||~isfinite(rho)||rho<0,return;end
sca=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));Q=eye(numel(lo));qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
[y,~,flag]=quadprog(2*Q,-2*Q*(nom./S),-(A.*S')./sca,b./sca,[],[],lo./S,hi./S,[],qopt);
if flag>0&&~isempty(y)&&all(isfinite(y)),w=min(hi,max(lo,S.*y));if min((A*w+b)./sca)>=-1e-9,u=w;end,end
end

function r=all_methods_joint16(P)
% Same cases, all constraints. Fixed parameters per named variant, not per-case tuning.
sc=common_cases16(P);modes={'SHIFT_CT','COM_CT','BACKSTEP_CT','ROM_ACT_CT','RECT_CT','IC_BASE_CT','IC_GAIN2_CT','IC_GAIN4_CT'};rows=cell(0,39);bad=false;H=.025;mg=(P.m+P.mL)*P.gravity;o=opts();G=CBF_COMMON_GEOMETRY(P);
for k=1:size(sc,1)
 x=sc{k,2};un=sc{k,3};parts=sc{k,4};pl=makeplanes(x,P,G,parts,o);
 for j=1:numel(modes)
  mode=modes{j};tm=tic;raw=startsWith(mode,'IC_');ident=0;
  if raw
   fac=2^(j-6);[A,b,l]=ic_joint(x,P,parts,[.02 .04],fac*[2 4 8 16]);lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=un;S=[20;1;1;1];
  else
   lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];nom=[2*(min(20,max(0,un(1)))-mg)/H^2;un(2:3)];S=[100;.42725;.57001];[A,b,l,ident]=ct_method16(x,mg,P,H,parts,o,mode,nom,lo,hi);
  end
  [w,flag,rho]=joint_qp16(A,b,lo,hi,nom,S);ms=1000*toc(tm);initial=min(l);oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;elseif ~raw,oo.geometryMode=3;end
  if raw,uu=min(hi,max(lo,nom));nb=research_tube(x,uu,P,H,parts,oo,zeros(6,1),false);ig=gaps(x,zeros(6,1),uu,P,G,pl,oo);else,uu=[mg;min(hi(2:3),max(lo(2:3),nom(2:3)));0];nw=min(hi,max(lo,nom));nb=poly_tube(x,mg,0,nw,P,H,parts,oo);ig=gaps(x,zeros(6,1),uu,P,G,pl,oo);end
  ng=nan(1,9);if isfield(nb,'intervalLower')&&((raw&&nb.tubeValid)||(~raw&&nb.valid)),ng=group_min16(nb.intervalLower,nb.planes);ng(~isfinite(ng))=NaN;end;ig=group_min16(ig,pl);tube=false;endex=NaN;inputMin=NaN;gm=nan(1,9);cor=NaN;
  if ~isempty(w)
   cor=norm((w-nom)./S);oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;elseif ~raw,oo.geometryMode=3;end
   if raw,bb=research_tube(x,w,P,H,parts,oo,zeros(6,1),false);inputMin=min([w-lo;hi-w]);fun=@(~,y)CBF_COMMON_MODEL(y,w,P);
   else,bb=poly_tube(x,mg,0,w,P,H,parts,oo);tt=mg+.5*w(1)*H^2;inputMin=min([mg;tt;20-mg;20-tt;1-abs(w(2:3))]);fun=@(t,y)CBF_COMMON_MODEL(y,[mg+.5*w(1)*t^2;w(2:3);0],P);end
   if isfield(bb,'intervalLower')&&((raw&&bb.tubeValid)||(~raw&&bb.valid)),gm=group_min16(bb.intervalLower,bb.planes);gm(~isfinite(gm))=NaN;end;tube=bb.passed;
   if tube
    [ts,X]=ode45(fun,linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
    endex=max(blocknorm(X(end,:)'-bb.endCenter)-bb.endRadius);
    bad=bad||endex>1e-8||inputMin< -1e-9;
    for ii=1:size(X,1)
     if raw
      ui=w;
     else
      ui=[mg+.5*w(1)*ts(ii)^2;w(2:3);0];
     end
     gg=gaps(X(ii,:)',zeros(6,1),ui,P,G,bb.planes,oo);
     bad=bad||any(gg<bb.intervalLower-1e-8);
    end
   end
  end
  rows(end+1,:)=[{sc{k,1},mode,initial,rho,flag,~isempty(w),tube,initial>=0&&tube&&~isempty(w),cor,ms,endex,inputMin},num2cell([gm,ig,ng])]; %#ok<AGROW>
  bad=bad||ident>1e-7;
 end
end
% Per-family minima are in their native units, not a common margin.
r=struct('passed',~bad,'scope','Common deterministic full-constraint CT tests; initial/pointwise QP/physical and envelope tube are distinct. Fixed ICCBF gain variants, activated ROM; no intersample Lie-stage or recursive certificate. yaw fixed zero for D2T; raw ICCBF 4 inputs.','cases',cell2table(rows,'VariableNames',{'Case','Method','InitialMin','JointMargin','QPFlag','Candidate','TubePass','InitialAndTube','ScaledCorrection','SearchMs','ODEEndExcess','InputReserve','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','InitialObsBody','InitialObsCable','InitialObsLoad','InitialGroundBody','InitialGroundCable','InitialGroundLoad','InitialBodyEnergy','InitialCableEnergy','InitialTension','NominalObsBody','NominalObsCable','NominalObsLoad','NominalGroundBody','NominalGroundCable','NominalGroundLoad','NominalBodyEnergy','NominalCableEnergy','NominalTension'}));
end

function [H,g,e,snap]=rom_activated16(z,P,mu,k,d,Ae)
% h1=2h+v. Smooth upper activation of d-k*h1; a_s=-2v+activation.
% d/dt h1+k*h1 >= d+e1, including at distant hover with a_s approx zero.
hr=[2;1;0;0];vr=[0;1;0;0];ar=[0;0;1;0];jr=[0;0;0;1];D=diag(ones(3,1),1);
y=d-k*hr'*z;ep=.02;r=hypot(y,ep);phi=.5*(y+r);dp=.5*(1+y/r);dd=.5*ep^2/r^3;
ys=-k*hr;yd=ys'*D*z;ydd=ys'*D^2*z;as=-2*vr'*z+phi;gas=-2*vr+dp*ys;
asd=-2*ar'*z+dp*yd;gasd=-2*ar+dd*yd*ys+dp*D'*ys;
asdd=-2*jr'*z+dd*yd^2+dp*ydd;e=[ar'*z-as;jr'*z-asd];E=[(ar-gas)';(jr-gasd)'];
H=hr'*z-e'*P*e/mu;g=hr-2*E'*P*e/mu;snap=asdd+Ae(2,:)*e;
end

function r=rom_smooth_identity16(P) %#ok<INUSD>
k=2;mu=1;d=.26;Ae=[0 1;-16 -8];At=Ae+k/2*eye(2);Pe=reshape(-(kron(eye(2),At')+kron(At',eye(2)))\reshape(eye(2),4,1),2,2);Pe=(Pe+Pe')/2;rows=zeros(0,6);err=0;reserve=inf;
for h=[.03 .1 .5 1 2 5]
 for v=[-.6 0 .4]
  z=[h;v;0;0];[H,g,e,snap]=rom_activated16(z,Pe,mu,k,d,Ae);zd=[z(2:4);snap];res=g'*zd+k*H-(d+e(1)+e'*e/mu);reserve=min(reserve,res);dt=1e-6/(1+norm(zd));Hp=rom_activated16(z+dt*zd,Pe,mu,k,d,Ae);Hm=rom_activated16(z-dt*zd,Pe,mu,k,d,Ae);er=abs((Hp-Hm)/(2*dt)-g'*zd)/(1+abs(g'*zd));err=max(err,er);old=rom_H(z,Pe,mu,k,d,Ae);rows(end+1,:)=[h,v,old,H,res,er]; %#ok<AGROW>
 end
end
r=struct('passed',reserve>=-1e-8&&err<1e-5,'scope','Exact smooth upper activation ROM tracking identity. Virtual snap unbounded witness only; joint physical input feasibility assessed separately.','cases',array2table(rows,'VariableNames',{'Gap','Velocity','OldBarrier','NewBarrier','IdentityReserve','DerivativeError'}));
end

function r=dt_geometry_joint16(P)
% Native discrete variants with same all-part certificate. No continuous
% HOCBF derivative appears here. Compare with and without optional decay.
sc=common_cases16(P);rows=cell(0,38);bad=false;G=CBF_COMMON_GEOMETRY(P);
for H=[.01 .025 .05]
 for k=1:size(sc,1)
  x=sc{k,2};un=sc{k,3};parts=sc{k,4};
  for mode=1:3
   o=opts();o.geometryMode=mode;o.substeps=max(4,ceil(H/(.025/12)));pl=makeplanes(x,P,G,parts,o);
   for decay=[false true]
    unclip=min([20;1;1;1],max([0;-1;-1;-1],un));nb=research_tube(x,unclip,P,H,parts,o,zeros(6,1),decay);ig=group_min16(nb.initial,nb.planes);ng=nan(1,9);if nb.tubeValid,ng=group_min16(nb.intervalLower,nb.planes);ng(~isfinite(ng))=NaN;end
    [u,b,ms,nev]=dt_candidate15(x,un,P,H,parts,o,decay);ok=~isempty(u);gm=nan(1,9);res=NaN;ex=NaN;cor=NaN;input=NaN;
    if ok,gm=group_min16(b.intervalLower,b.planes);res=min(b.terminalLower-b.terminalTarget);cor=norm((u-un)./[20;1;1;1]);input=min([u-[0;-1;-1;-1];[20;1;1;1]-u]);[~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-13));ex=max(blocknorm(X(end,:)'-b.endCenter)-b.endRadius);bad=bad||ex>1e-8||~b.passed||input<0;for ii=1:size(X,1),gg=gaps(X(ii,:)',zeros(6,1),u,P,G,b.planes,o);bad=bad||any(gg<b.intervalLower-1e-8);end;end
    rows(end+1,:)=[{H,sc{k,1},mode,decay,ok,ms,nev,cor,res,ex,input},num2cell([gm,ig,ng])]; %#ok<AGROW>
   end
  end
 end
end
r=struct('passed',~bad,'scope','Native discrete full interval tube for exact sphere/capsule (1), shifted load envelope (2), directional COM envelope (3). All angles, tension, ground and input bounds joint. No global search or recursive guarantee. Fixed cone enforced by cable energy.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Geometry1True2Shift3COM','DecayRequired','Certified','SearchMs','Evaluations','ScaledCorrection','TerminalReserve','ODEEndExcess','InputReserve','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','InitialObsBody','InitialObsCable','InitialObsLoad','InitialGroundBody','InitialGroundCable','InitialGroundLoad','InitialBodyEnergy','InitialCableEnergy','InitialTension','NominalObsBody','NominalObsCable','NominalObsLoad','NominalGroundBody','NominalGroundCable','NominalGroundLoad','NominalBodyEnergy','NominalCableEnergy','NominalTension'}));
end

function d=stopdist16(v,a,H)
% v >=0. Full braking for N complete samples, then fractional acceleration
% in final sample. Continuous path stays monotone until zero velocity.
v=max(0,v);N=floor(v/(a*H));rem=max(0,v-N*a*H);d=v*N*H-.5*a*(N*H)^2+.5*H*rem;
end
function b=vertical_barrier16(z,v,low,high,ap,am,H)
b=[z-low-stopdist16(-v,ap,H);high-z-stopdist16(v,am,H)];
end
function r=dt_vertical_kernel16(P)
% Exact vertical invariant submanifold, ONLY benchmark (not a 3-D controller).
% Static obstacle below/above along vertical, full shape support geometry.
G=CBF_COMMON_GEOMETRY(P);M=P.m+P.mL;mg=M*P.gravity;o=opts();Tlo=o.tensionMin*M/P.mL+1e-6;ap=20/M-P.gravity;am=P.gravity-Tlo/M;assert(ap>0&&am>0);
parts=[obs([0;0;-.5],.2),obs([0;0;5],.25)];low=max([G.loadSafetyRadius,G.cableSafetyRadius,-.5+.2+G.loadSafetyRadius])+1e-5;high=5-.25-P.cableL-max(G.droneSafetyRadius,G.cableSafetyRadius)-1e-5;assert(high>low);rows=cell(0,10);bad=false;
for H=[.005 .01 .025 .05 .1]
 for v=[-1 -.3 0 .3 1]
  b1=stopdist16(-v,ap,H);b2=stopdist16(v,am,H);z=(low+b1+high-b2)/2;if min(vertical_barrier16(z,v,low,high,ap,am,H))<0,continue;end
  x=hover(P);x(10)=z;x(13)=v;nsteps=0;minb=inf;minphys=inf;err=0;inputMin=inf;
  while nsteps<ceil(abs(v)/min(ap,am)/H)+2
   vz=x(13);a=min(ap,max(-am,-vz/H));T=M*(P.gravity+a);u=[T;0;0;0];zz=x(10);tt=[0 H];if a~=0&&-vz/a>0&&-vz/a<H,tt(end+1)=-vz/a;end;zs=zz+vz*tt+.5*a*tt.^2;
   x1=x;x1(10)=zz+vz*H+.5*a*H^2;x1(13)=vz+a*H;bb=vertical_barrier16(x1(10),x1(13),low,high,ap,am,H);minb=min(minb,min(bb));
   pl=makeplanes(x,P,G,parts,o);for t=tt,y=x;y(10)=zz+vz*t+.5*a*t^2;y(13)=vz+a*t;minphys=min(minphys,min(gaps(y,zeros(6,1),u,P,G,pl,o)));end
   inputMin=min(inputMin,min([T-Tlo;20-T]));[~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));err=max(err,norm(X(end,:)'-x1,inf));x=x1;nsteps=nsteps+1;
   if abs(x(13))<1e-10,break;end
  end
  ok=minb>=-1e-9&&minphys>=-1e-9&&inputMin>=-1e-9&&abs(x(13))<1e-9&&err<1e-8;bad=bad||~ok;rows(end+1,:)={H,v,z,nsteps,minb,minphys,inputMin,x(10),err,ok}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&~isempty(rows),'scope','Exact ZOH vertical stopping-set proof on upright no-swing submanifold, analytic extrema and full physical geometry/angles/tension/input check. Not general 3-D safety filter or a priority for Z.','cases',cell2table(rows,'VariableNames',{'Dt','InitialV','InitialZ','Steps','InvariantMin','PhysicalMin','InputReserve','FinalZ','ODEError','Certified'}));
end


function r=flat_candidate_joint16(P)
% Flat reference is used to PROPOSE held physical inputs. Not a certificate
% for the smooth flat reference itself or state-dependent tension extension.
% All constraints are checked on the actual ZOH trajectory with carried radius.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,17);bad=false;parts=[obs([3;0;2],.4),obs([0;-3;3],.4)];
for H=[.01 .025 .05]
 for amp=[.5 1 2]
  o=opts();o.substeps=max(12,ceil(H/.0005));[x,~,~]=flat_reconstruct(0,P,amp);z=x;rad=zeros(6,1);N=4;gm=inf(1,9);input=inf;valid=true;ex=-inf;actual=x;tensionErr=0;steps=0;
  for k=1:N
   [xr,u,j]=flat_reconstruct((k-1)*H,P,amp);[~,a]=CBF_COMMON_MODEL(xr,u,P);eta=(P.m*P.cableL*dot(a.pTdot,a.pTdot)-u(1)*dot(xr(14:16),a.b3))/(P.m+P.mL);tensionErr=max(tensionErr,abs(eta-j.eta(1)));input=min(input,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));
   b=research_tube(z,u,P,H,parts,o,rad,false);if ~b.tubeValid,valid=false;break;end
   gm=min(gm,group_min16(b.intervalLower,b.planes));if ~b.passed,valid=false;break;end
   [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 H],actual,odeset('RelTol',1e-11,'AbsTol',1e-13));actual=X(end,:)';ex=max(ex,max(blocknorm(actual-b.endCenter)-b.endRadius));z=b.endCenter;rad=b.endRadius;steps=steps+1;
  end
  gm(~isfinite(gm))=NaN;[xf,~,~]=flat_reconstruct(steps*H,P,amp);err=norm(actual(8:10)-xf(8:10));bad=bad||ex>1e-8||tensionErr>1e-8||(valid&&input<0);rows(end+1,:)=[{H,amp,valid,steps,input,ex,err,tensionErr},num2cell(gm)]; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Flatness-derived physical ZOH proposals, tension consistency and full constraint interval verification with carried uncertainty; not smooth flat-trajectory or actual tension-extension certificate, no recursive guarantee.','cases',cell2table(rows,'VariableNames',{'Dt','Amplitude','PlanCertified','Steps','InputReserve','ODEEndExcess','LoadReferenceTrackingError','TensionReconstructionError','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}));
end

function r=recursive_certificate17(P)
% Conditional exact-model sampled forward invariance witness.
% The certified controller state includes the retained input suffix and
% its state enclosures. Never infer a certificate from a QP exit flag.
% This test uses full 3-D physical geometry and all constraints together.
% Backward integration constructs ONE witness scenario; it is not a solver.
% A forward-created state is tested separately, and failure is reported.
rows=cell(0,19);bad=false;accepted=0;completed=0;details=cell(0,1);
for H=[.01 .025 .05]
 c=improved_local_set(P,H,[0;0;2]);o=opts();o.substeps=max(48,ceil(H/.00025));
 parts=[obs([4;0;3],.4),obs([0;-4;3],.4)];G=CBF_COMMON_GEOMETRY(P);
 assert(c.passed,'CBFMethod:TerminalProof');
 for mode=1:2
  p=[.4;-.2;2];N=3;U=repmat(c.u0,1,N);
  if mode==1
   % Known multi-axis plan to a safe hover; initial state generated backwards.
   U(1,:)=c.u0(1)+[.12 .08 -.04];U(2:3,:)=[.004 .003 -.001;-.002 .001 .002];
   x=hover(P);x(8:10)=p;
   for j=N:-1:1
    [~,X]=ode45(@(~,y)-CBF_COMMON_MODEL(y,U(:,j),P),[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-14));x=X(end,:)';
   end
   x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
   x(17:19)=x(17:19)-x(14:16)*dot(x(14:16),x(17:19));
  else
   % Forward-selected state, not generated by backward integration.
   % Linear sampled feedback proposes a plan, certified by nonlinear tube.
   N=6;U=zeros(4,N);[~,~,V]=svd(c.C*(c.Ad+c.Bd*c.K)*(c.C\eye(16)));
   z0=c.C\(1.02*c.R*V(:,end));x=unchart(z0,p);z=z0;
   for j=1:N,U(:,j)=c.u0+c.K*z;z=(c.Ad+c.Bd*c.K)*z;end
  end
  [ini,iniRatio]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);
  [ok,centers,radii,planGap]=plan_tube15(x,U,P,H,parts,o);term=false;ratio=NaN;pterm=p;termMargin=NaN;
  if ok,[term,ratio,termMargin,pterm]=translated_terminal15(centers(:,end),radii(:,end),c,P,parts,o,[]);end
  accept=ok&&term;steps=0;tailSteps=0;maxEx=-inf;maxRatio=NaN;minPhys=inf;minInput=inf;rejectInput=false;rejectState=false;rejectCenter=false;complete=false;
  if accept
   accepted=accepted+1;actual=x;
   % Negative control: input outside physical box, and a stale state packet.
   invalid=U(:,1);invalid(1)=21;
   tmp=research_tube(actual,invalid,P,H,parts,o,zeros(6,1),false);rejectInput=~tmp.passed;
   stale=centers(:,1);stale(8)=stale(8)+radii(3,1)+.01;
   rejectState=any(blocknorm(stale-centers(:,1))>radii(:,1));
   [wrong,~,~,~]=translated_terminal15(centers(:,end),radii(:,end),c,P,parts,o,[4;0;3]);rejectCenter=~wrong;
   % Deliberately no new accepted candidate. Apply the certified suffix.
   % Tube membership transfers the existential plan witness to next state.
   for j=1:N
    if any(blocknorm(actual-centers(:,j))>radii(:,j)+1e-10),bad=true;break;end
    u=U(:,j);minInput=min(minInput,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),actual,odeset('RelTol',1e-12,'AbsTol',1e-14));
    pl=makeplanes(centers(:,j),P,G,parts,o);
    for jj=1:size(X,1),minPhys=min(minPhys,min(gaps(X(jj,:)',zeros(6,1),u,P,G,pl,o)));end
    actual=X(end,:)';ex=max(blocknorm(actual-centers(:,j+1))-radii(:,j+1));maxEx=max(maxEx,ex);steps=steps+1;
    if ex>1e-10,bad=true;break;end
   end
   [inTerminal,actualRatio]=translated_terminal15(actual,zeros(6,1),c,P,parts,o,pterm);
   maxRatio=actualRatio;
   if steps==N&&inTerminal
    % Terminal center fixed: analytic invariant set supplies a witness for
    % every state in the set, under sampled state feedback (not CT feedback).
    for j=1:8
     zz=chart(actual,pterm);u=c.u0+c.K*zz;
     minInput=min(minInput,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));
     [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),actual,odeset('RelTol',1e-12,'AbsTol',1e-14));pl=makeplanes(actual,P,G,parts,o);
     for jj=1:size(X,1),minPhys=min(minPhys,min(gaps(X(jj,:)',zeros(6,1),u,P,G,pl,o)));end
     actual=X(end,:)';ra=norm(c.C*chart(actual,pterm))/c.R;maxRatio=max(maxRatio,ra);tailSteps=tailSteps+1;
     if ra>1+1e-9,bad=true;break;end
    end
   end
   complete=steps==N&&tailSteps==8&&rejectInput&&rejectState&&rejectCenter&&minPhys>=0&&minInput>=0&&maxRatio<=1+1e-9;
   bad=bad||~complete;completed=completed+complete;
  end
  if ~isfinite(minPhys),minPhys=NaN;end;if ~isfinite(minInput),minInput=NaN;end;if ~isfinite(maxEx),maxEx=NaN;end
  rows(end+1,:)={H,mode,ini,iniRatio,ok,term,ratio,termMargin,planGap,rejectInput,rejectState,rejectCenter,steps,tailSteps,maxEx,maxRatio,minPhys,minInput,complete}; %#ok<AGROW>
  details{end+1}=struct('H',H,'mode',mode,'input',U,'centers',centers,'radii',radii,'terminalCenter',pterm,'physicalInputReserve',minInput,'accepted',accept); %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted>0&&completed==accepted,'scope','Retained-suffix + translated local terminal witness: conditional exact-model, fixed H, static obstacles, real arithmetic. Full physical interval tube for plan, analytic terminal invariance, ODE check only. Invalid input/state/center mutations. Forward-selected plan may fail; no global guarantee, no online optimizer.','acceptedCount',accepted,'completedCount',completed,'details',{details},'cases',cell2table(rows,'VariableNames',{'Dt','Mode1KnownWitness2ForwardProposal','InitialTerminalIn','InitialTerminalRatio','PlanIntervalCertified','TerminalCertified','TerminalUpperRatio','TerminalMargin','PlanMinGap','RejectedOutOfBox','RejectedStaleState','RejectedWrongCenter','SuffixSteps','TerminalSteps','ODEEndExcess','ActualMaxTerminalRatio','ODEPhysicalMin','PhysicalInputReserve','WitnessCompleted'}));
end

function r=ground_recovery18(P)
% Exact invariant vertical submanifold: stop at a sample, then hover forever.
% This is a counterexample to equating negative HOCBF lower stages with
% physical impossibility; not a 3-D controller or prioritization of z.
sc=common_cases16(P);x0=sc{5,2};parts=sc{5,4};G=CBF_COMMON_GEOMETRY(P);o=opts();M=P.m+P.mL;mg=M*P.gravity;
rows=cell(0,12);bad=false;
for H=[.005 .01 .025 .05 .1]
 x=x0;U=zeros(4,0);phys=inf;input=inf;err=0;
 for j=1:ceil(abs(x0(13))/((20/M-P.gravity)*H))+2
  a=min(20/M-P.gravity,max(0,-x(13)/H));u=[min(20,M*(P.gravity+a));0;0;0];a=u(1)/M-P.gravity;
  tt=[0 H];if a>0&&-x(13)/a>0&&-x(13)/a<H,tt(end+1)=-x(13)/a;end
  pl=makeplanes(x,P,G,parts,o);for t=tt,y=x;y(10)=x(10)+t*x(13)+.5*t*t*a;y(13)=x(13)+t*a;phys=min(phys,min(gaps(y,zeros(6,1),u,P,G,pl,o)));end
  y=x;y(10)=x(10)+H*x(13)+.5*H*H*a;y(13)=x(13)+H*a;
  [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-14));err=max(err,norm(X(end,:)'-y,inf));
  input=min(input,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));U(:,end+1)=u;x=y; %#ok<AGROW>
  if abs(x(13))<1e-12,break;end
 end
 hoverU=[mg;0;0;0];pl=makeplanes(x,P,G,parts,o);hoverGap=min(gaps(x,zeros(6,1),hoverU,P,G,pl,o));hoverResidual=norm(CBF_COMMON_MODEL(x,hoverU,P),inf);
 oo=o;oo.substeps=max(48,ceil(H/.00025));[ok,centers,radii,pm]=plan_tube15(x0,U,P,H,parts,oo);tr=false;ra=NaN;
 if ok,c=improved_local_set(P,H,[0;0;2]);[tr,ra]=translated_terminal15(centers(:,end),radii(:,end),c,P,parts,oo,[]);end
 pass=phys>0&&input>=-1e-12&&hoverGap>0&&hoverResidual<1e-10&&err<1e-9;bad=bad||~pass;
 rows(end+1,:)={H,size(U,2),U(1,1),x(10),x(10)-G.loadSafetyRadius,phys,hoverGap,err,ok,tr,ra,pass}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact vertical invariant-submanifold braking then hover, full physical constraints. Analytic monotone vertical interval and endpoint hover, ODE cross-check. Full 3-D tube/terminal gate separately reported; not a 3-D controller.','cases',cell2table(rows,'VariableNames',{'Dt','Steps','FirstThrust','StopZ','StopGroundGap','PhysicalMin','HoverMin','ODEError','TubeCertified','LocalTerminalCertified','TerminalRatio','ExactVerticalWitness'}));
end

function [Z,F]=plan_linear_map18(c,N)
% Eliminate only free terminal translation; retain 13 other coordinates.
Z=null(c.C(:,7:9)')'*c.C;F=zeros(size(Z,1),4*N);D=eye(16);S=diag([20 1 1 1]);
for j=N:-1:1,F(:,4*j-3:4*j)=Z*D*c.Bd*S;D=D*c.Ad;end
end
function [xf,valid]=flow_plan18(x,U,P,H)
valid=true;xf=x;
for j=1:size(U,2)
 [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,U(:,j),P),[0 H],xf,odeset('RelTol',1e-9,'AbsTol',1e-11));xf=X(end,:)';
 if any(~isfinite(xf)),valid=false;return;end
end
end
function r=forward_plan18(P)
% Candidate generation is not a proof. Fixed horizon and entire input box;
% use linear terminal sensitivity to propose a sequence, then exact-model
% tube + translated terminal gate. No backward-generated initial states.
H=.025;c=improved_local_set(P,H,[0;0;2]);assert(c.passed);o=opts();o.substeps=50;o.margin=1e-7;sc=common_cases16(P);S=[20;1;1;1];base=c.u0./S;lo=[0;-1;-1;-1];hi=ones(4,1);rows=cell(0,14);bad=false;
% Include independently chosen small nonzero multi-axis perturbations;
% the physical common cases are not selected for easy terminal recovery.
x=hover(P);x(11:13)=[.001;-.001;.002];x(5:7)=[.001;-.001;.001];sc(end+1,:)={'forward_small_3d',x,c.u0,sc{1,4}};
for N=[10 20 40]
 [Z,F]=plan_linear_map18(c,N);Fi=pinv(F);lb=repmat(lo-base,N,1);ub=repmat(hi-base,N,1);
 for k=1:size(sc,1)
  tm=tic;x=sc{k,2};parts=sc{k,4};p=x(8:10);z=chart(x,p);[ini,iniRatio]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);v=zeros(4*N,1);target=-Z*(c.Ad^N)*z;ratio=inf;numOK=false;it=0;
  for j=1:3
   it=j;dv=Fi*target;v=min(ub,max(lb,v+dv));U=S.*(reshape(v,4,N)+base);[xf,numOK]=flow_plan18(x,U,P,H);
   if ~numOK,break;end
   target=-Z*chart(xf,p);ratio=norm(target)/c.R;
   if ratio<=.25,break;end
  end
  % The clipping here is only a proposal, not a search-domain restriction
  % or infeasibility proof. All inputs checked by the interval evaluator.
  U=S.*(reshape(v,4,N)+base);[ok,centers,radii,pm]=plan_tube15(x,U,P,H,parts,o);term=false;ra=NaN;mm=NaN;ex=NaN;
  if ok
   [term,ra,mm]=translated_terminal15(centers(:,end),radii(:,end),c,P,parts,o,[]);
   if numOK,ex=max(blocknorm(xf-centers(:,end))-radii(:,end));bad=bad||ex>1e-8;end
  end
  reserve=min(min([U-[0;-1;-1;-1];[20;1;1;1]-U]));bad=bad||reserve< -1e-12;
  rows(end+1,:)={sc{k,1},N,H,ini,iniRatio,it,numOK,ratio,ok,term,ra,mm,ex,1000*toc(tm)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Forward independent states, finite horizon linear terminal sensitivity proposal with nonlinear shooting endpoint correction and full physical box. Final tube + translated terminal gate, no global optimization or completeness. PASS_CHECK means no contradiction; may find no certified plan. Offline plan timings, not RT.','cases',cell2table(rows,'VariableNames',{'Case','HorizonSteps','Dt','InitialTerminalIn','InitialRatio','Iterations','NumericalFlowOK','NumericProjectedRatio','PlanTubeCertified','TerminalCertified','TerminalUpperRatio','TerminalMargin','ODEEndExcess','TotalMs'}));
end

% Interval arithmetic on ordinary Taylor coefficients. Each row is [lo,hi].
% Real-arithmetic enclosure; no claim of IEEE directed rounding.
function y=i18const(a,n)
y=zeros(n,2);y(1,:)=[a a];
end
function y=i18scale(a,s)
if s>=0,y=s*a;else,y=s*a(:,[2 1]);end
end
function y=i18mul(a,b)
v=[a(1)*b(1),a(1)*b(2),a(2)*b(1),a(2)*b(2)];y=[min(v) max(v)];
end
function y=i18div(a,b)
assert(b(1)>0,'CBFMethod:IntervalDenominator','Interval denominator lower bound is not strictly positive.');y=i18mul(a,[1/b(2),1/b(1)]);
end
function y=i18conv(a,b,n)
y=zeros(n,2);
for j=1:n
 for k=max(1,j+1-size(b,1)):min(j,size(a,1))
  y(j,:)=y(j,:)+i18mul(a(k,:),b(j+1-k,:));
 end
end
end
function y=i18dot(a,b,n)
y=zeros(n,2);for j=1:numel(a),y=y+i18conv(a{j},b{j},n);end
end
function y=i18cross(a,b,n)
y=cell(3,1);for j=1:3,k=mod(j,3)+1;l=mod(j+1,3)+1;y{j}=i18conv(a{k},b{l},n)+i18scale(i18conv(a{l},b{k},n),-1);end
end
function y=i18proj(a,v,n)
y=zeros(n,2);for j=1:numel(a),y=y+i18scale(a{j}(1:n,:),v(j));end
end
function b=i18axis(q,n)
b=cell(3,1);
b{1}=2*(i18conv(q{2},q{4},n)+i18conv(q{1},q{3},n));
b{2}=2*(i18conv(q{3},q{4},n)+i18scale(i18conv(q{1},q{2},n),-1));
b{3}=i18conv(q{1},q{1},n)+i18conv(q{4},q{4},n)+i18scale(i18conv(q{2},q{2},n)+i18conv(q{3},q{3},n),-1);
end
function X=i18jet(x,rad,T,Td,w,P,varargin)
% Polynomial extension of original equations, agrees on unit manifold.
% State block ball enclosed by componentwise interval box.
rr=repelem(rad(:),[4;3;3;3;3;3]);X=cell(19,1);
for j=1:19,X{j}=[x(j)-rr(j),x(j)+rr(j)];end
Tc=[T;Td;repmat(.5*w(1),1,2);zeros(2,2)];M=P.m+P.mL;L=P.cableL;J=P.J(:);tau=[w(2:3);0];if ~isempty(varargin),tau(3)=varargin{1};end
for n=1:4
 q=X(1:4);om=X(5:7);p=X(14:16);wc=X(17:19);b=i18axis(q,n);v=i18cross(wc,p,n);
 f=cell(19,1);f{1}=i18scale(i18dot(q(2:4),om,n),-.5);
 c=i18cross(q(2:4),om,n);Jw=cell(3,1);for j=1:3,Jw{j}=i18scale(om{j},J(j));end
 gyro=i18cross(om,Jw,n);ca=i18cross(p,b,n);
 ss=i18conv(Tc,i18dot(p,b,n),n)+i18scale(i18dot(v,v,n),-P.m*L);
 for j=1:3
  f{1+j}=.5*(i18conv(q{1},om{j},n)+c{j});
  f{4+j}=i18scale(i18const(tau(j),n)+i18scale(gyro{j},-1),1/J(j));
  f{7+j}=X{10+j};f{10+j}=i18scale(i18conv(ss,p{j},n),1/M);
  f{13+j}=v{j};f{16+j}=i18scale(i18conv(Tc,ca{j},n),-1/(P.m*L));
 end
 f{13}=f{13}+i18const(-P.gravity,n);if isfield(P,'dstx'),f{11}=f{11}+i18const(P.dstx,n);end;if isfield(P,'dsty'),f{12}=f{12}+i18const(P.dsty,n);end
 for j=1:19,X{j}(n+1,:)=f{j}(n,:)/n;end
end
end
function s=i18sqrt(a)
assert(a(1,1)>0,'CBFMethod:IntervalSqrt','Interval square-root lower bound is not strictly positive.');n=size(a,1);s=zeros(n,2);s(1,:)=sqrt(a(1,:));
for j=2:n
 b=a(j,:);for k=2:j-1,b=b+i18scale(i18mul(s(k,:),s(j+1-k,:)),-1);end
 s(j,:)=i18div(b,2*s(1,:));
end
end
function v=i18stages(h,lam)
v=zeros(numel(lam)+1,2);v(1,:)=h(1,:);
for k=1:numel(lam),h=(1:size(h,1)-1)'.*h(2:end,:)+lam(k)*h(1:end-1,:);v(k+1,:)=h(1,:);end
end
function [gg,aa,tt]=i18all(x,rad,T,Td,w,P,pl,o,mode)
% Bounds on ALL geometric HOCBF stages; on body BQ,FQ; cable E,Psi;
% and tension barrier and two stages. Fixed plane across the interval.
X=i18jet(x,rad,T,Td,w,P);G=CBF_COMMON_GEOMETRY(P);gg=zeros(0,5,2);b=i18axis(X(1:4),5);q=X(14:16);v=i18cross(X(17:19),q,5);
for j=1:numel(pl)
 p=pl(j);off=-dot(p.n,p.c)-p.support;
 if strcmp(mode,'SHIFT_CT')
  switch p.body
  case 1,ss=P.cableL;rs=G.droneSafetyRadius;rl=rs;
  case 2,ss=[0 P.cableL];rs=G.cableSafetyRadius;rl=rs;
  case 3,ss=.1;rl=G.loadSafetyRadius+ss;rs=sqrt(G.loadSafetyRadius*rl);
  end
 else
  ss=P.m*P.cableL/(P.m+P.mL);rs=0;rl=0;d=directional_offset(p.n,P,G,o.cableDeg);off=off+d(p.body);
 end
 for l=ss
  z=i18proj(X(8:10),p.n,5)+i18scale(i18proj(q,p.n,5),-l)+i18const(off,5);
  if rl==rs,z=z+i18const(-rs,5);else
   nq=i18proj(q,p.n,5);r2=i18const(rs^2,5)+(rl^2-rs^2)*i18conv(nq,nq,5);
   % Zeroth square is nonnegative even if interval crosses zero.
   r2(1,1)=max(rs^2,r2(1,1));rho=i18sqrt(r2);z=z+i18scale(rho,-1);
  end
  h=i18stages(z,[2 4 8 16]);gg(end+1,:,:)=reshape(h,[1 5 2]); %#ok<AGROW>
 end
end
BQ=b{3}+i18const(-cosd(o.bodyDeg),5)+i18scale(i18dot(X(5:6),X(5:6),5),-o.bodyRatePenalty);bv=i18stages(BQ,4);
cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);E=i18scale(q{3},-1)+i18const(-cosd(o.cableDeg),5)+i18scale(i18dot(v,v,5),-cl);ev=i18stages(E,8);aa=[bv;ev];
Tc=[T;Td;repmat(.5*w(1),1,2);zeros(2,2)];t=i18scale(P.m*P.cableL*i18dot(v,v,5)+i18scale(i18conv(Tc,i18dot(q,b,5),5),-1),P.mL/(P.m+P.mL))+i18const(-o.tensionMin,5);tt=i18stages(t,[2 4]);
end
function [err]=i18point_check(x,T,Td,w,P)
% Zero-radius Taylor interval against installed generated jet, all 19 states.
X=i18jet(x,zeros(6,1),[T T],[Td Td],w,P);J=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);err=0;
for j=1:19,err=max(err,max(max(abs(X{j}-J.stateTaylor(j,:)')))/(1+max(abs(J.stateTaylor(j,:)))));end
end
function b=stage_tube18(x,T,Td,w,P,H,parts,o,mode)
% First-exit block tube reused, but now every subinterval evaluates full
% high-order stages on enclosed state and thrust/rate ranges. No point-only
% stage acceptance. This is a candidate certifier, not a new optimizer.
N=o.substeps;dt=H/N;z=x;rad=zeros(6,1);G=CBF_COMMON_GEOMETRY(P);pl=makeplanes(z,P,G,parts,o);oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;else,oo.geometryMode=3;end
mn=inf(1,5);ma=inf(4,1);mt=inf(3,1);phys=inf;valid=true;
for i=1:N
 s=(i-1)*dt;u=[T+Td*s+.5*w(1)*s*s;w(2:3);0];t=[s;s+dt];if w(1)~=0,q=-Td/w(1);if q>s&&q<s+dt,t(end+1)=q;end,end
 Ts=T+Td*t+.5*w(1)*t.^2;Tr=[min(Ts) max(Ts)];dr=sort(Td+w(1)*[s s+dt]);
 if Tr(1)<0||Tr(2)>20||any(abs(w(2:3))>1),valid=false;break;end
 dT=max(abs(Ts-u(1)));df=[0;0;0;dT/(P.m+P.mL);0;dT/(P.m*P.cableL)];f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=rad+dt*(v+df)+1e-12;
 for k=1:18
  need=rad+dt*(v+df+variation(z,u,P,r))+1e-12;if all(r>=need),break;end;r=max(r,need)*1.05+1e-12;
  if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<rad+dt*(v+df+variation(z,u,P,r))+1e-12),valid=false;break;end
 [gg,aa,tt]=i18all(z,r,Tr,dr,w,P,pl,o,mode);mn=min(mn,min(gg(:,:,1),[],1));ma=min(ma,aa(:,1));mt=min(mt,tt(:,1));
 g=gaps(z,r,u,P,G,pl,oo);g(end)=g(end)-P.mL/(P.m+P.mL)*dT;phys=min(phys,min(g));
 rad=rad+dt*(variation(z,u,P,r)+df);zn=z+dt*f;zz=zn;if min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,valid=false;break;end
 zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));rad=rad+blocknorm(zn-zz);z=zn;
end
renew=NaN;if valid
 Te=T+Td*H+.5*w(1)*H^2;de=Td+w(1)*H;newpl=makeplanes(z,P,G,parts,o);[gg,aa,tt]=i18all(z,rad,[Te Te],[de de],w,P,newpl,o,mode);v=gg(:,1:4,1);renew=min([v(:);aa([1 3 4],1);tt(1:2,1)]);
end
b=struct('valid',valid,'stages',mn,'angles',ma,'tension',mt,'physical',phys,'renew',renew,'endCenter',z,'endRadius',rad);
end
function r=ct_stage_interval18(P)
% Distinguish a one-interval geometric high-order proof, actual physical
% certificate, and next lower-stage membership. No recursive claim.
sc=common_cases16(P);G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;o=opts();o.margin=1e-7;S=[100;.42725;.57001];rows=cell(0,21);bad=false;err=0;
for k=1:size(sc,1),err=max(err,i18point_check(sc{k,2},mg,.23,[20;.1;-.2],P));end
assert(err<1e-9,'CBFMethod:IntervalJetMismatch');
for H=[.01 .025 .05]
 for k=1:size(sc,1)
  x=sc{k,2};un=sc{k,3};parts=sc{k,4};lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];nom=[2*(min(20,max(0,un(1)))-mg)/H^2;un(2:3)];
  for mode={'SHIFT_CT','COM_CT'}
   tm=tic;[A,bb,l]=ct_method16(x,mg,P,H,parts,o,mode{1},nom,lo,hi);[w,flag,rho]=joint_qp16(A,bb,lo,hi,nom,S);v=nan(1,5);a=nan(4,1);ten=nan(3,1);p=NaN;nxt=NaN;cert=false;lower=false;allcert=false;ex=NaN;nv=0;
   if ~isempty(w)
    % Fine subdivision fixed before evaluation (not local input search).
    oo=o;oo.substeps=max(12,ceil(H/.001));nv=oo.substeps;b=stage_tube18(x,mg,0,w,P,H,parts,oo,mode{1});
    if b.valid
     v=b.stages;a=b.angles;ten=b.tension;p=b.physical;nxt=b.renew;cert=p>=o.margin;
     lower=cert&&min([v(1:4)';a([1 3 4]);ten(1:2)])>=o.margin;
     allcert=lower&&min([v(:);a(:);ten(:)])>=o.margin;
     [~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[mg+.5*w(1)*t*t;w(2:3);0],P),[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-14));ex=max(blocknorm(X(end,:)'-b.endCenter)-b.endRadius);bad=bad||ex>1e-8;
    end
   end
   rows(end+1,:)=[{H,sc{k,1},mode{1},min(l),rho,~isempty(w),cert,lower,allcert,nxt,ex,nv,1000*toc(tm)},num2cell([v,min(a),min(ten),p])]; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Interval Taylor enclosure of fixed-plane HOCBF stages and physical tube under actual quadratic thrust. Exact-model real arithmetic; no directed rounding, no feasibility proof if rejected, no recursive guarantee. Next-plane lower stages evaluated using enclosure-centered plane. Point jet cross-check against generated file.','pointJetRelativeError',err,'cases',cell2table(rows,'VariableNames',{'Dt','Case','Method','InitialMin','JointMargin','Candidate','PhysicalTubeCertified','LowerStageTubeCertified','AllStageTubeCertified','RenewedPlaneLowerMin','ODEEndExcess','Substeps','TotalMs','Psi0Min','Psi1Min','Psi2Min','Psi3Min','Psi4Min','AngleStageMin','TensionStageMin','PhysicalMin'}));
end

% REV019: keep all prior test paths unchanged. New research evaluators below.
function r=ct_stage_diagnostic19(P)
% For a fixed input and fixed normal, negative ODE sample suggests a true
% stage violation, whereas negative interval lower alone is inconclusive.
% ODE values are numerical diagnostics, never acceptance certificates.
sc=common_cases16(P);H=.025;mg=(P.m+P.mL)*P.gravity;G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;
lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];S=[100;.42725;.57001];rows=cell(0,18);bad=false;
for k=1:size(sc,1)
 x=sc{k,2};un=sc{k,3};parts=sc{k,4};nom=[2*(min(20,max(0,un(1)))-mg)/H^2;un(2:3)];pl=makeplanes(x,P,G,parts,o);
 for mode={'SHIFT_CT','COM_CT'}
  [A,bb,l]=ct_method16(x,mg,P,H,parts,o,mode{1},nom,lo,hi);
  [w,~,rho]=joint_qp16(A,bb,lo,hi,nom,S);
  [rho2,wl,fl]=joint_margin(A,bb,lo,hi);
  candidates={w,'MIN_MOD_QP';wl,'MAX_POINT_MARGIN_LP'};
  for j=1:2
   wj=candidates{j,1};if isempty(wj)||any(~isfinite(wj))||(j==2&&(fl<=0||rho2<0)),continue;end
   if any(wj<lo-1e-9)||any(wj>hi+1e-9),bad=true;continue;end
   wj=min(hi,max(lo,wj));t=tic;
   % For ODE diagnostic use the very same held input and initial plane.
   [ts,ys]=ode45(@(t,y)CBF_COMMON_MODEL(y,[mg+.5*wj(1)*t*t;wj(2:3);0],P),linspace(0,H,21),x,odeset('RelTol',1e-12,'AbsTol',1e-14));
   ns=inf(1,12);
   for ii=1:numel(ts)
    T=mg+.5*wj(1)*ts(ii)^2;Td=wj(1)*ts(ii);
    [g,a,b]=i18all(ys(ii,:)',zeros(6,1),[T T],[Td Td],wj,P,pl,o,mode{1});
    ns=min(ns,[min(g(:,:,1),[],1),a(:,1)',b(:,1)']);
   end
   for N=[25 100]
    oo=o;oo.substeps=N;c=stage_tube18(x,mg,0,wj,P,H,parts,oo,mode{1});lb=nan(1,12);cert=false;contr=false;
    if c.valid
     lb=[c.stages,c.angles',c.tension'];
     cert=min([lb,c.physical])>=o.margin;
     contr=any(lb>ns+1e-7*(1+abs(ns)));bad=bad||contr;
    end
    % Each row identifies one of 12 stage groups, not one mixed-unit minimum.
    names={'PSI0','PSI1','PSI2','PSI3','PSI4','BQ','FQ','E','PSI_CABLE','TENSION0','TENSION1','TENSION2'};
    for m=1:12
     status='BOUND_INCONCLUSIVE';
     if ~c.valid,status='TUBE_INVALID';elseif ns(m)<-1e-7,status='NEGATIVE_ODE_SAMPLE';elseif lb(m)>=o.margin,status='INTERVAL_CERTIFIED';end
     rows(end+1,:)={sc{k,1},mode{1},candidates{j,2},H,N,min(l),rho,rho2,names{m},ns(m),lb(m),status,c.physical,c.renew,cert,contr,1000*toc(t),norm(wj(2:3))}; %#ok<AGROW>
    end
   end
  end
 end
end
r=struct('passed',~bad,'scope','Fixed-candidate diagnostics: numerical ODE sample versus real-arithmetic stage enclosure; two full-box point candidates, fixed planes, two subdivisions. Not a new certified optimizer or recursive proof. Negative ODE samples are numerical evidence only.','cases',cell2table(rows,'VariableNames',{'Case','Method','CandidateKind','Dt','Substeps','InitialMin','QPMargin','LPMargin','Stage','ODESampleMin','IntervalLower','Diagnosis','PhysicalLower','RenewedPlaneLower','AllStageCertified','Contradiction','CumulativeMs','TorqueNorm'}));
end

function A=comparison19(z,r,u,P)
% For any TWO exact trajectories in the same first-exit ball:
% d_i = norm(x_i-y_i); Dini^+ d <= A*d componentwise. All states have
% unit quaternion and unit cable direction. Constant raw held input.
% w and wc are uniform upper bounds on the two trajectories' rates.
w=norm(z(5:7))+r(2);wc=norm(z(17:19))+r(6);
T=abs(u(1));mL=P.m*P.cableL;M=P.m+P.mL;J=P.J(:);
A=zeros(6);
A(1,1)=.5*w;A(1,2)=.5;
A(2,2)=2*w*(max(J)-min(J))/min(J);
A(3,4)=1;
A(4,1)=2*T/M;A(4,5)=(2*T+3*mL*wc^2)/M;A(4,6)=2*mL*wc/M;
A(5,5)=wc;A(5,6)=1;
A(6,1)=2*T/mL;A(6,5)=T/mL;
end

function b=taylor_tube19(x,u,P,H,parts,o,rad0,varargin)
% Validated endpoint enclosure using a fourth-order Taylor coefficient
% remainder plus block comparison for initial uncertainty. Polynomial
% extension coincides with common nonlinear model on unit manifold.
% All formulas real arithmetic; no floating point outward rounding.
x=x(:);u=u(:);rad=rad0(:);N=o.substeps;dt=H/N;z=x;G=CBF_COMMON_GEOMETRY(P);
assert(numel(rad)==6&&all(isfinite(rad))&&all(rad>=0)&&N>=1&&N==round(N)&&H>0);
assert(numel(u)==4&&all(isfinite(u)));
b=struct('valid',false,'passed',false,'endCenter',x,'endRadius',rad,'physical',-inf,'localMax',nan(6,1),'planes',[]);
if any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]),return;end
assert(abs(norm(x(1:4))-1)<1e-10&&abs(norm(x(14:16))-1)<1e-10);
% Normalize center only and explicitly add the correction to radius.
z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));rad=rad+blocknorm(z-x);
pl=makeplanes(z,P,G,parts,o);phys=inf;localMax=zeros(6,1);w=[0;u(2:3)];
wantTrace=~isempty(varargin)&&varargin{1};if wantTrace,traceX=zeros(19,N);traceR=zeros(6,N);end
for i=1:N
 f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);rr=rad+dt*v+1e-12;
 for j=1:18
  need=rad+dt*(v+variation(z,u,P,rr))+1e-12;
  if all(rr>=need),break;end
  rr=max(rr,need)*1.05+1e-12;
  if any(~isfinite(rr))||max(rr)>1e4,break;end
 end
 if any(~isfinite(rr))||max(rr)>1e4||any(rr<rad+dt*(v+variation(z,u,P,rr))+1e-12),return;end
 if wantTrace,traceX(:,i)=z;traceR(:,i)=rr;end
 phys=min(phys,min(gaps(z,rr,u,P,G,pl,o)));
 % Taylor's theorem for each component at the exact center trajectory:
 % x_c(dt)=sum_{j=0}^3 c_j dt^j + c_4(x_c(xi)) dt^4.
 % The fourth coefficient at every point is enclosed by the interval jet.
 J0=i18jet(z,zeros(6,1),[u(1) u(1)],[0 0],w,P,u(4));
 J4=i18jet(z,rr,[u(1) u(1)],[0 0],w,P,u(4));
 zn=zeros(19,1);e=zeros(19,1);
 for j=1:19
  c=mean(J0{j},2);zn(j)=c(1:4)'*(dt.^(0:3))'+c(5)*dt^4;
  e(j)=max(abs(J4{j}(5,:)-c(5)))*dt^4;
 end
 % Two actual trajectories in the first-exit ball have block difference
 % bounded by exp(A*dt)*rad. Add independent local Taylor remainder.
 if any(~isfinite(zn))||any(~isfinite(e))||min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,return;end
 loc=blocknorm(e);localMax=max(localMax,loc);
 A=comparison19(z,rr,u,P);rad=max(0,expm(A*dt))*rad+loc;
 zz=zn;zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));
 rad=rad+blocknorm(zn-zz);z=zn;
end
phys=min(phys,min(gaps(z,rad,u,P,G,pl,o)));
b=struct('valid',true,'passed',phys>=o.margin,'endCenter',z,'endRadius',rad,'physical',phys,'localMax',localMax,'planes',pl);
if wantTrace,b.traceX=traceX;b.traceR=traceR;end
end

function [ok,xc,rad,pm]=taylor_plan19(x,U,P,H,parts,o)
xc=x;rad=zeros(6,1);ok=true;pm=inf;
for j=1:size(U,2)
 b=taylor_tube19(xc,U(:,j),P,H,parts,o,rad);
 if ~b.valid||~b.passed,ok=false;return;end
 xc=b.endCenter;rad=b.endRadius;pm=min(pm,b.physical);
end
end

function [U,ratio,numOK]=same_proposal19(x,c,P,H,N)
% Reproduce REV018 proposal without changing initial states or input box.
[Z,F]=plan_linear_map18(c,N);Fi=pinv(F);S=[20;1;1;1];base=c.u0./S;
lb=repmat([0;-1;-1;-1]-base,N,1);ub=repmat(ones(4,1)-base,N,1);
p=x(8:10);z=chart(x,p);v=zeros(4*N,1);target=-Z*(c.Ad^N)*z;ratio=inf;numOK=false;
for j=1:3
 v=min(ub,max(lb,v+Fi*target));U=S.*(reshape(v,4,N)+base);
 [xf,numOK]=flow_plan18(x,U,P,H);
 if ~numOK,break;end
 target=-Z*chart(xf,p);ratio=norm(target)/c.R;
 if ratio<=.25,break;end
end
end

function r=dt_taylor_test19(P)
% First test all common scenarios with a deterministic full-box candidate.
% Then compare the SAME forward plan with Euler and Taylor certificates.
% No solver success is used as the acceptance criterion.
sc=common_cases16(P);rows=cell(0,15);bad=false;mg=(P.m+P.mL)*P.gravity;
for H=[.01 .025 .05]
 o=opts();o.substeps=max(8,ceil(H/.0025));o.margin=1e-7;c=improved_local_set(P,H,[0;0;2]);assert(c.passed);
 for k=1:size(sc,1)
  x=sc{k,2};u=min([20;1;1;1],max([0;-1;-1;-1],sc{k,3}));parts=sc{k,4};
  % Nonzero initial uncertainty explicitly tested, not silently reset.
  for initial={zeros(6,1),1e-7*ones(6,1)}
   rad0=initial{1};t=tic;be=research_tube(x,u,P,H,parts,o,rad0,false);me=1000*toc(t);
   t=tic;bt=taylor_tube19(x,u,P,H,parts,o,rad0);mt=1000*toc(t);
   [xf,ok]=flow_plan18(x,u,P,H);ee=NaN;et=NaN;re=NaN;rt=NaN;te=false;tt=false;
   if be.tubeValid
    ee=max(blocknorm(xf-be.endCenter)-be.endRadius);re=norm(be.endRadius);
    [te,~]=translated_terminal15(be.endCenter,be.endRadius,c,P,parts,o,[]);
   end
   if bt.valid
    et=max(blocknorm(xf-bt.endCenter)-bt.endRadius);rt=norm(bt.endRadius);
    [tt,~]=translated_terminal15(bt.endCenter,bt.endRadius,c,P,parts,o,[]);
   end
   bad=bad||~ok||ee>1e-8||et>1e-8;
   rows(end+1,:)={sc{k,1},H,1,o.substeps,norm(rad0),be.passed,bt.passed,te&&be.passed,tt&&bt.passed,re,rt,ee,et,me,mt}; %#ok<AGROW>
  end
 end
end
% Forward 3D perturbation and ground case from REV018.
H=.025;c=improved_local_set(P,H,[0;0;2]);o=opts();o.margin=1e-7;
x=hover(P);x(11:13)=[.001;-.001;.002];x(5:7)=[.001;-.001;.001];
cases={'forward_small_3d',x,sc{1,4};'ground_approach',sc{5,2},sc{5,4}};
plans=cell(0,15);
for k=1:size(cases,1)
 for N=[20 40]
  x=cases{k,2};parts=cases{k,3};[U,numRatio,numOK]=same_proposal19(x,c,P,H,N);
  [xf,ok]=flow_plan18(x,U,P,H);assert(ok&&numOK);
  for sub=[10 50]
   o.substeps=sub;t=tic;[oe,ce,er,~]=plan_tube15(x,U,P,H,parts,o);me=1000*toc(t);
   t=tic;[ot,ct,tr,~]=taylor_plan19(x,U,P,H,parts,o);mt=1000*toc(t);
   et=false;tt=false;re=NaN;rt=NaN;ee=NaN;ex=NaN;
   if oe,[et,re]=translated_terminal15(ce(:,end),er(:,end),c,P,parts,o,[]);ee=max(blocknorm(xf-ce(:,end))-er(:,end));end
   if ot,[tt,rt]=translated_terminal15(ct,tr,c,P,parts,o,[]);ex=max(blocknorm(xf-ct)-tr);end
   bad=bad||ee>1e-8||ex>1e-8;
   plans(end+1,:)={cases{k,1},H,N,sub,numRatio,oe,ot,et,tt,re,rt,ee,ex,me,mt}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Real-arithmetic fourth-order Taylor endpoint remainder and Metzler block comparison propagation, original raw ZOH dynamics, all physical interval constraints, initial uncertainty retained. Independent numerical ODE center cross-check, not exhaustive validation. Same REV018 input proposals; no global search, no directed rounding, offline only.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Steps','Substeps','InitialRadiusNorm','EulerPhysical','TaylorPhysical','EulerTerminal','TaylorTerminal','EulerRadiusNorm','TaylorRadiusNorm','EulerODEExcess','TaylorODEExcess','EulerMs','TaylorMs'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','Steps','Substeps','NumericProjectedRatio','EulerPhysical','TaylorPhysical','EulerTerminal','TaylorTerminal','EulerUpperRatio','TaylorUpperRatio','EulerODEExcess','TaylorODEExcess','EulerMs','TaylorMs'}));
end

% REV020: shared state Taylor jet across all geometric and tension rows.
function h=shape_cached20(X,P,n,s)
cc=X(8:10,:)-s.fraction*P.cableL*X(14:16,:);cc(:,1)=cc(:,1)+s.worldOffset;
t=n'*X(14:16,:);tt=conv(t,t);rr=(s.long^2-s.short^2)*tt(1:5);rr(1)=rr(1)+s.short^2;
% sqrt of support-radius Taylor series, using rho^2=rr.
y=zeros(1,5);y(1)=sqrt(rr(1));for k=1:4,y(k+1)=(rr(k+1)-sum(y(2:k).*y(k:-1:2)))/(2*y(1));end
z=n'*cc-y;h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for k=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(k)*z(1:end-1);h(k+1)=z(1);end
end
function v=tension_cached20(X,T,w,P,o)
Q=X(1:4,1:3);q=X(14:16,1:3);vQ=X(14:16,2:4).*[1 2 3];
b=axis_series(Q,3);s=zeros(1,3);r=zeros(1,3);
for j=1:3,a=conv(q(j,:),b(j,:));s=s+a(1:3);a=conv(vQ(j,:),vQ(j,:));r=r+a(1:3);end
s=conv(s,[T 0 .5*w(1)]);z=P.mL/(P.m+P.mL)*(P.m*P.cableL*r-s(1:3));z(1)=z(1)-o.tensionMin;v=zeros(3,1);v(1)=z(1);z=z(2:end).*(1:2)+2*z(1:end-1);v(2)=z(1);v(3)=z(2)+4*z(1);
end
function [A,b,l,ident]=ct_cached20(x,T,P,H,parts,o,mode,nom,lo,hi)
% Fixed normals for a sample. Cable capsule is enforced using both endpoints
% for SHIFT. COM bounds are valid only while the configured cone is safe.
G=CBF_COMMON_GEOMETRY(P);pl=makeplanes(x,P,G,parts,o);A=[];b=[];l=[];ident=0;
W=[zeros(3,1),eye(3)];X=cell(1,4);for jj=1:4,J=CBF_REAL_D2T_JET(x,T,0,W(1,jj),[W(2:3,jj);0],P);X{jj}=J.stateTaylor;end
[~,~,BF]=force_data(x,T,P);k=2;mu=1;d=mu/4+.01;Ae=[0 1;-16 -8];At=Ae+k/2*eye(2);Pe=reshape(-(kron(eye(2),At')+kron(At',eye(2)))\reshape(eye(2),4,1),2,2);Pe=(Pe+Pe')/2;
for j=1:numel(pl)
 p=pl(j);off=-p.n'*p.c-p.support;
 if strcmp(mode,'SHIFT_CT')
  switch p.body
   case 1,sh=shift_shapes_mk('DRONE',1,G.droneSafetyRadius,G.droneSafetyRadius,'',zeros(3,1));
   case 2,sh=[shift_shapes_mk('CABLE_END',0,G.cableSafetyRadius,G.cableSafetyRadius,'',zeros(3,1)),shift_shapes_mk('CABLE_END',1,G.cableSafetyRadius,G.cableSafetyRadius,'',zeros(3,1))];
   case 3,r=G.loadSafetyRadius;s=.1;sh=shift_shapes_mk('LOAD',s/P.cableL,sqrt(r*(r+s)),r+s,'',zeros(3,1));
  end
  for z=sh
   q=shape_cached20(X{1},P,p.n,z)+off*[1 2 8 64 1024];aa=zeros(1,3);
   for a=1:3,w=zeros(3,1);w(a)=1;v=shape_cached20(X{a+1},P,p.n,z)+off*[1 2 8 64 1024];aa(a)=v(5)-q(5);end
   A=[A;aa];b=[b;q(5)];l=[l;q(1:4)']; %#ok<AGROW>
  end
 else
  dd=directional_offset(p.n,P,G,o.cableDeg);z=(p.n'*(X{1}(8:10,:)-P.m*P.cableL/(P.m+P.mL)*X{1}(14:16,:)))'.*factorial((0:4)');z(1)=z(1)+off+dd(p.body);a4=p.n'*BF/(P.m+P.mL);
  switch mode
   case 'COM_CT',v=stage_cached20(z'./factorial(0:4));aa=a4;bb=v(5);ll=v(1:4)';
   case 'BACKSTEP_CT',[v,g]=bs_chain_fixed(z(1:4),[.25;1;4],2);aa=g(4)*a4;bb=g'*z(2:5)+2*v;ll=[z(1);v];
   case 'ROM_ACT_CT',[v,g,e,snap]=rom_activated16(z(1:4),Pe,mu,k,d,Ae);ss=z(2:5);ss(4)=snap;ident=max(ident,max(0,d+e(1)+e'*e/mu-(g'*ss+k*v)));aa=g(4)*a4;bb=g'*z(2:5)+k*v;ll=[z(1);v];
   case 'RECT_CT',[v,g,hh]=rect_H(z(1:4));aa=g(4)*a4;bb=g'*z(2:5)+8*v;ll=[hh(1:2);v];
   otherwise,error('CBFMethod:Mode','Unknown CT method');
  end
  A=[A;aa];b=[b;bb];l=[l;ll]; %#ok<AGROW>
 end
end
a=struct('y',[x;T;0],'P',P,'H',H,'tz',0,'lo',lo,'hi',hi,'wn',nom,'o',o);br=CBF_REAL_D2T_ANGLE_ROWS('rows',a,zeros(3,1));cr=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a);tv=tension_cached20(X{1},T,W(:,1),P,o);tb=tv(3);ti=tv(1:2);ta=zeros(1,3);for jj=1:3,tv2=tension_cached20(X{jj+1},T,W(:,jj+1),P,o);ta(jj)=tv2(3)-tb;end;A=[A;br.A;cr.A;ta];b=[b;br.b;cr.b;tb];l=[l;br.lower;cr.B0;cr.psi0;ti];
end

function h=stage_cached20(z)
h=zeros(1,5);h(1)=z(1);lambda=[2 4 8 16];
for i=1:4,z=(1:(numel(z)-1)).*z(2:end)+lambda(i)*z(1:end-1);h(i+1)=z(1);end
end

function [w,flag]=point_qp20(A,b,lo,hi,nom,S,qopt)
% The LP margin is useful offline, not necessary for validating a QP solution.
w=[];flag=1;nom=min(hi,max(lo,nom));sc=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));
if all((A*nom+b)./sc>=0),w=nom;return;end
[v,~,flag]=quadprog(2*eye(3),-2*nom./S,-(A.*S')./sc,b./sc,[],[],lo./S,hi./S,[],qopt);
if flag>0&&~isempty(v)&&all(isfinite(v))
 u=min(hi,max(lo,S.*v));if min((A*u+b)./sc)>=-1e-9,w=u;end
end
end
function r=ct_cached_test20(P)
% Benchmark point-row assembly separately from QP and interval certificate.
% No inference of intersample or recursive safety from these row timings.
sc=common_cases16(P);S=[100;.42725;.57001];mg=(P.m+P.mL)*P.gravity;o=opts();o.margin=1e-7;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,14);bad=false;
for H=[.01 .025 .05]
 lo=[-2*mg/H^2;-1;-1];hi=[2*(20-mg)/H^2;1;1];
 for k=[1 3 4 7]
  x=sc{k,2};un=sc{k,3};nom=[2*(min(20,max(0,un(1)))-mg)/H^2;un(2:3)];
  for count=[1 4 8]
   parts=sc{k,4};parts=parts(1);for jj=2:count,ang=2*pi*jj/count;parts(jj)=obs([4*cos(ang);4*sin(ang);3],.4);end
   for mode={'SHIFT_CT','COM_CT','BACKSTEP_CT','ROM_ACT_CT','RECT_CT'}
    [A0,b0,l0]=ct_method16(x,mg,P,H,parts,o,mode{1},nom,lo,hi);
    [A,b,l]=ct_cached20(x,mg,P,H,parts,o,mode{1},nom,lo,hi);
    d=max(abs([A(:)-A0(:);b-b0;l-l0])./(1+abs([A0(:);b0;l0])));bad=bad||d>1e-9;
    old=zeros(3,1);new=old;qp=old;total=old;w=[];
    for rep=1:3
     tm=tic;ct_method16(x,mg,P,H,parts,o,mode{1},nom,lo,hi);old(rep)=1000*toc(tm);
     tm=tic;[A,b,l]=ct_cached20(x,mg,P,H,parts,o,mode{1},nom,lo,hi);new(rep)=1000*toc(tm);
     tq=tic;[w,flag]=point_qp20(A,b,lo,hi,nom,S,qopt);qp(rep)=1000*toc(tq);total(rep)=1000*toc(tm);
    end
    cert=false;verifyMs=NaN;ini=min(l);if ~isempty(w)&&any(strcmp(mode{1},{'SHIFT_CT','COM_CT'}))
     oo=o;oo.substeps=max(8,ceil(H/.001));tm=tic;bt=stage_tube18(x,mg,0,w,P,H,parts,oo,mode{1});verifyMs=1000*toc(tm);
     cert=ini>=0&&bt.valid&&min([bt.stages,bt.angles',bt.tension',bt.physical,bt.renew])>=o.margin;
    end
    rows(end+1,:)={H,sc{k,1},count,mode{1},d,median(old),median(new),median(qp),max(total),verifyMs,~isempty(w),cert,ini,flag}; %#ok<AGROW>
   end
  end
 end
end
r=struct('passed',~bad,'scope','Identical point rows using 4 generated jets shared across all geometry and tension constraints; actual installed angle evaluators unchanged. Direct QP without diagnostic LP. Timing for point work only; CT interval verification measured separately for SHIFT/COM, not a recursive certificate; warm 3 repetitions, no WCET or production execution claim.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Obstacles','Method','RelativeRowError','OldRowsMedianMs','CachedRowsMedianMs','QPMedianMs','PointPathMaxMs','StageVerifyMs','Candidate','StageAndRenewCertified','InitialMin','QPFlag'}));
end

function [E,G]=compare_input20(x,P,H,rateCap)
% All pairs of exact unit-manifold trajectories, arbitrary CONSTANT raw
% physical input in full box. Initial rate differences <= rateCap.
% Energy of rigid body: d||sqrt(J) w||/dt <= ||inv(sqrt(J)) tau||.
% Cable angular rate derivative <= Tmax/(m*L).
J=P.J(:);M=P.m+P.mL;mL=P.m*P.cableL;
w=norm(x(5:7));wc=norm(x(17:19));
wmax=sqrt(max(J)/min(J))*(w+rateCap)+H*sqrt(3)/min(J);
wcmax=wc+rateCap+H*20/mL;
r=[0;wmax-w;0;0;0;wcmax-wc];A=comparison19(x,r,[20;0;0;0],P);
B=zeros(6,4);B(2,2:4)=1./J';B(4,1)=1/M;B(6,1)=1/mL;
F=expm([A B;zeros(4,10)]*H);E=max(0,F(1:6,1:6));G=max(0,F(1:6,7:10));
end
function a=rt_compile20(x,U,P,H,parts,o,c)
% Offline: nominal Taylor traces plus an input/state perturbation tube.
% At every step, ||block difference|| <= E*d+G*abs(du) for 0<=s<=H.
% This is an INNER certified admissible set, not a full-box search proof.
N=size(U,2);Ggeo=CBF_COMMON_GEOMETRY(P);S=[20;1;1;1];rateCap=.01;
a=struct('valid',false,'ratio',NaN,'beta',NaN,'minGap',NaN,'compileMs',NaN,'tries',0,'N',N);tm=tic;
if any(~isfinite(U(:)))||any(any(U<[0;-1;-1;-1]))||any(any(U>[20;1;1;1])),return;end
X=zeros(19,N+1);X(:,1)=x;loc=zeros(6,N);E=zeros(6,6,N);G=zeros(6,4,N);tr=cell(1,N);
for k=1:N
 b=taylor_tube19(X(:,k),U(:,k),P,H,parts,o,zeros(6,1),true);
 if ~b.valid||~b.passed,a.compileMs=1000*toc(tm);return;end
 tr{k}=b;X(:,k+1)=b.endCenter;loc(:,k)=b.endRadius;
 [E(:,:,k),G(:,:,k)]=compare_input20(X(:,k),P,H,rateCap);
end
% Design a robust tube offline, reducing the nonzero input budget only if
% needed. The online set is defined by its proven budgets, not this search.
for beta=10.^(-3:-1:-13)
 a.tries=a.tries+1;rad=zeros(6,N+1);D=zeros(6,N);Tcap=zeros(1,N);rad(:,1)=1e-11+beta*1e-3;mg=inf;ok=true;
 for k=1:N
  if any(rad([2 6],k)>rateCap),ok=false;break;end
  D(:,k)=E(:,:,k)*rad(:,k)+G(:,:,k)*(beta*S)+1e-12;
  rad(:,k+1)=loc(:,k)+D(:,k)+1e-12;
  ix=G(:,1,k)>0;Tcap(k)=min([20;D(ix,k)./G(ix,1,k)]);
  b=tr{k};
  for j=1:size(b.traceX,2)
   v=gaps(b.traceX(:,j),b.traceR(:,j)+D(:,k),U(:,k),P,Ggeo,b.planes,o);
   v(end)=v(end)-P.mL/(P.m+P.mL)*Tcap(k);mg=min(mg,min(v));
  end
  v=gaps(X(:,k+1),rad(:,k+1),U(:,k),P,Ggeo,b.planes,o);
  v(end)=v(end)-P.mL/(P.m+P.mL)*Tcap(k);mg=min(mg,min(v));
  if mg<o.margin||any(~isfinite(rad(:,k+1))),ok=false;break;end
 end
 if ~ok,continue;end
 [term,ratio,clear,p]=translated_terminal15(X(:,end),rad(:,end),c,P,parts,o,[]);
 if term&&ratio<=.95
  a=struct('valid',true,'P',P,'H',H,'parts',parts,'o',o,'X',X,'rad',rad,'E',E,'G',G,'D',D,'U',U,'N',N,'term',c,'p',p,'ratio',ratio,'beta',beta,'minGap',min(mg,clear),'Tcap',Tcap,'compileMs',1000*toc(tm),'tries',a.tries);return;
 end
end
a.compileMs=1000*toc(tm);
end
function [u,alpha,ok,res]=rt_select20(a,k,x,un,P,H,parts,o)
% Deadline-independent finite arithmetic path, no ODE/LP/QP/expm/jet here.
% k is the applied-step index owned by the caller, not a free optimizer
% variable. Do not reuse on model/period/environment change.
u=[];alpha=NaN;ok=false;res=NaN;
if ~a.valid||~isequal(P,a.P)||~isequal(H,a.H)||~isequal(parts,a.parts)||~isequal(o,a.o)||~isscalar(k)||k<1||k~=floor(k)||k>a.N+1,return;end
if numel(x)~=19||numel(un)~=4||any(~isfinite([x(:);un(:)])),return;end
x=x(:);un=un(:);if abs(norm(x(1:4))-1)>1e-9||abs(norm(x(14:16))-1)>1e-9||abs(dot(x(14:16),x(17:19)))>1e-9,return;end
lo=[0;-1;-1;-1];hi=[20;1;1;1];
if k==a.N+1
 if x(1)<=0||x(16)>=0,return;end
 z=chart(x,a.p);res=a.term.R-norm(a.term.C*z);if res<0,return;end
 v=a.term.u0+a.term.K*z;if any(v<lo|v>hi),return;end
 u=v;alpha=0;ok=true;return;
end
d=blocknorm(x-a.X(:,k));if any(d>a.rad(:,k)),return;end
ref=a.U(:,k);delta=min(hi,max(lo,un))-ref;v=a.G(:,:,k)*abs(delta);slack=a.D(:,k)-a.E(:,:,k)*d;
if any(slack<0),return;end
ix=v>0;alpha=min([1;slack(ix)./v(ix)]);if delta(1)~=0,alpha=min(alpha,a.Tcap(k)/abs(delta(1)));end
% Strict inward padding of an active face, not a safety slack variable.
alpha=max(0,min(1,alpha));if alpha<1,alpha=alpha*(1-1e-8);end
u=min(hi,max(lo,ref+alpha*delta));res=min(a.D(:,k)-a.E(:,:,k)*d-a.G(:,:,k)*abs(u-ref));
ok=all(isfinite(u))&&all(u>=lo&u<=hi)&&res>=0&&abs(u(1)-ref(1))<=a.Tcap(k);
if ~ok,u=[];end
end
function r=dt_rt_test20(P)
% Offline compiler and online path timed separately. Deliberately large raw
% nominal changes, all 4 inputs considered on the same ray. Real model ODE
% check outside online timer; test is not a general obstacle avoidance solver.
sc=common_cases16(P);rows=cell(0,24);steps=cell(0,13);bad=false;accepted=0;complete=0;detail=cell(0,1);
for H=[.01 .025 .05]
 c=improved_local_set(P,H,[0;0;2]);o=opts();o.margin=1e-7;o.substeps=max(8,ceil(H/.0025));
 x=hover(P);x(11:13)=[.001;-.001;.002];x(5:7)=[.001;-.001;.001];
 cases={'forward_small_3d',x,sc{1,4};'ground_approach',sc{5,2},sc{5,4};'small_3d_multi',x,[sc{1,4},obs([0;-4;3],.4)]};
 for m=1:size(cases,1)
  x=cases{m,2};parts=cases{m,3};N=round(.5/H);tm=tic;[U,numRatio,numOK]=same_proposal19(x,c,P,H,N);proposalMs=1000*toc(tm);
  a=struct('valid',false,'compileMs',NaN,'ratio',NaN,'beta',NaN,'minGap',NaN,'tries',0);if numOK,a=rt_compile20(x,U,P,H,parts,o,c);end
  count=0;maxEx=NaN;mx=NaN;p95=NaN;md=NaN;late=0;budgetLate=0;modCount=0;maxMod=NaN;minPhys=NaN;mut=false;done=false;
  if a.valid
   accepted=accepted+1;actual=x;maxEx=-inf;minPhys=inf;maxMod=0;ms=[];
   stale=x;stale(8)=stale(8)+a.rad(3,1)+.01;Pbad=P;Pbad.mL=P.mL+.01;partsBad=parts;partsBad(1).center=partsBad(1).center+[.01;0;0];
   [~,~,k1]=rt_select20(a,1,stale,c.u0,P,H,parts,o);[~,~,k2]=rt_select20(a,1,x,c.u0,P,H*2,parts,o);[~,~,k3]=rt_select20(a,1,x,c.u0,Pbad,H,parts,o);[~,~,k4]=rt_select20(a,1,x,c.u0,P,H,partsBad,o);[~,~,k5]=rt_select20(a,0,x,c.u0,P,H,parts,o);mut=~any([k1 k2 k3 k4 k5]);bad=bad||~mut;
   Ggeo=CBF_COMMON_GEOMETRY(P);
   for j=1:N+8
    idx=min(j,N+1);nom=c.u0+[3*sin(j);.5*cos(j);.5*sin(2*j);.2*cos(2*j)];
    % Repeated timing includes context guard, membership, input selection,
    % and output check. All repeated calls use the same actual state.
    mm=zeros(20,1);for rep=1:20,tm=tic;[u,alpha,yes,res]=rt_select20(a,idx,actual,nom,P,H,parts,o);mm(rep)=1000*toc(tm);end
    ms=[ms;mm]; %#ok<AGROW>
    if ~yes,bad=true;break;end
    if j<=N,change=norm(u-a.U(:,j));else,change=0;end
    modCount=modCount+(change>1e-12);maxMod=max(maxMod,change);
    [~,Xn]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),actual,odeset('RelTol',1e-12,'AbsTol',1e-14));pl=makeplanes(actual,P,Ggeo,parts,o);
    g=inf;for jj=1:size(Xn,1),g=min(g,min(gaps(Xn(jj,:)',zeros(6,1),u,P,Ggeo,pl,o)));end
    actual=Xn(end,:)';minPhys=min(minPhys,g);
    if j<=N,ex=max(blocknorm(actual-a.X(:,j+1))-a.rad(:,j+1));else,ex=norm(c.C*chart(actual,a.p))/c.R-1;end
    maxEx=max(maxEx,ex);count=count+1;bad=bad||ex>1e-9||g<-1e-8;
    steps(end+1,:)={H,cases{m,1},j,j>N,alpha,res,change,norm(u-nom),median(mm),max(mm),ex,g,min([u-[0;-1;-1;-1];[20;1;1;1]-u])}; %#ok<AGROW>
   end
   if ~isempty(ms),ss=sort(ms);md=median(ms);p95=ss(ceil(.95*numel(ss)));mx=max(ms);late=sum(ms>=1000*H);budgetLate=sum(ms>=200*H);end
   done=count==N+8&&mut;complete=complete+done;bad=bad||~done;
  end
  rows(end+1,:)={H,cases{m,1},N,numOK,numRatio,proposalMs,a.compileMs,a.valid,a.beta,a.ratio,a.minGap,a.tries,count,done,modCount,maxMod,md,p95,mx,late,budgetLate,mut,maxEx,minPhys}; %#ok<AGROW>
  detail{size(rows,1)}=struct('budget20PercentMisses',budgetLate,'mutationRejected',mut,'odeExcess',maxEx,'odePhysicalMin',minPhys); %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted>0&&complete==accepted,'scope','Offline nominal Taylor trace and robust block comparison for ALL raw inputs in physical box, precomputed certified inner input tube. Online bounded arithmetic ray selector, terminal ZOH feedback. Exact model/static obstacles/period, exact physical unit state, no directed rounding. Times exclude offline compiler, ODE, HLC, communications and trajectory correction; no WCET or general recovery claim. Failure to compile is not infeasibility.','details',{detail},'cases',cell2table(rows,'VariableNames',{'Dt','Case','Steps','ProposalOK','NumericRatio','ProposalMs','CompileMs','Compiled','Beta','TerminalUpperRatio','PhysicalLower','CompileTries','AppliedSteps','Completed','ModifiedSuffixSteps','MaxPlanInputCorrection','OnlineMedianMs','OnlineP95Ms','OnlineMaxMs','OnlineDeadlineMisses','Budget20PercentMisses','MutationRejected','MaxODEExcess','MinODEPhysical'}),'planCases',cell2table(steps,'VariableNames',{'Dt','Case','Step','TerminalPhase','Alpha','AlgebraicReserve','PlanInputCorrection','NominalCorrection','OnlineMedianMs','OnlineMaxMs','ODEExcess','ODEPhysicalMin','InputReserve'}));
end


function [E,dE]=energy21(x,u,P,pg0,kp,kb,kc)
% Exact mechanical kinetic energy plus shaped COM, body and cable potentials.
% This is a candidate, not a claimed CBF.
[dx,a]=CBF_COMMON_MODEL(x,u,P);q=x(14:16);wc=x(17:19);om=x(5:7);M=P.m+P.mL;L=P.cableL;ell=P.m*L/M;
v=x(11:13);qd=a.pTdot;qdd=cross(dx(17:19),q)+cross(wc,qd);vQ=v-L*qd;aQ=dx(11:13)-L*qdd;
r=x(8:10)-ell*q-pg0;vg=v-ell*qd;
E=.5*P.m*(vQ'*vQ)+.5*P.mL*(v'*v)+.5*sum(P.J(:).*om.^2)+.5*kp*(r'*r)+kb*(1-a.b3(3))+kc*(1+q(3));
bzd=2*([1;-1;-1;1].*x(1:4))'*dx(1:4);
dE=P.m*vQ'*aQ+P.mL*v'*dx(11:13)+sum(P.J(:).*om.*dx(5:7))+kp*r'*vg-kb*bzd+kc*qd(3);
end
function r=energy_barrier21(P)
% A geometric containment proof is not a controlled-invariance proof.
% Construct exact boundary witnesses with no instantaneous energy authority.
G=CBF_COMMON_GEOMETRY(P);o=opts();M=P.m+P.mL;L=P.cableL;ell=P.m*L/M;mu=P.m*P.mL/M;
kp=4;kb=1;kc=1;pg0=hover(P);pg0=pg0(8:10)-ell*pg0(14:16);parts=[obs([4;0;3],.4),obs([0;-4;3],.4)];
rows=cell(0,13);bad=false;maxAffine=0;
for emax=[.0025 .01 .025]
 rp=sqrt(2*emax/kp);rq=sqrt(2*emax/kc);rb=sqrt(2*emax/kb);rw=sqrt(2*emax/min(P.J));rqd=sqrt(2*emax/(mu*L^2));
 % q,b3 unit: q'b3=-1+||q+b3||^2/2. Constant thrust lower guarantees positive tension throughout the energy set.
 d=-1+.5*(rq+rb)^2;assert(d<0);Tlo=(o.tensionMin+1e-4)*M/(-P.mL*d);
 body=1-emax/kb-cosd(o.bodyDeg)-o.bodyRatePenalty*rw^2;
 cl=P.m*L/(2*M*P.gravity);cable=1-emax/kc-cosd(o.cableDeg)-cl*rqd^2;
 x0=hover(P);pl=makeplanes(x0,P,G,parts,o);pLrad=rp+ell*rq;pQrad=rp+(L-ell)*rq;gg=zeros(numel(pl),1);
 for j=1:numel(pl)
  p=pl(j);dL=p.n'*(x0(8:10)-p.c)-pLrad;dQ=p.n'*(x0(8:10)-L*x0(14:16)-p.c)-pQrad;
  switch p.body,case 1,gg(j)=dQ-G.droneSafetyRadius-p.support;case 2,gg(j)=min(dQ,dL)-G.cableSafetyRadius-p.support;case 3,gg(j)=dL-G.loadSafetyRadius-p.support;end
 end
 geom=min(gg);contained=min([geom;body;cable;20-Tlo])>0;
 for az=[0 pi/2 pi]
  % Horizontal aligned displacement and velocity, no body/cable rotation.
  % E=emax exactly; dE=kp*r'*v>0 independent of ALL T,tau.
  n=[cos(az);sin(az);0];x=x0;x(8:10)=x(8:10)+sqrt(emax/kp)*n;x(11:13)=sqrt(emax/M)*n;
  vals=zeros(16,1);for j=0:15,bits=bitget(uint16(j),1:4);u=[Tlo+(20-Tlo)*double(bits(1));(2*double(bits(2:4))-1)'];[E,vals(j+1)]=energy21(x,u,P,pg0,kp,kb,kc);end
  target=emax*sqrt(kp/M);maxAffine=max(maxAffine,max(abs(vals-target)));bad=bad||~contained||abs(E-emax)>1e-10||min(vals)<=0||max(abs(vals-target))>1e-10;
  rows(end+1,:)={emax,az,contained,geom,body,cable,Tlo,E,min(vals),max(vals),target,min(vals)>0,rp}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'maxBoundaryIdentityError',maxAffine,'scope','Exact-model shaped mechanical energy sublevel containment for all geometry/angle and a positive-tension input interval. Boundary witness violates Nagumo for every raw physical input (energy derivative independent of inputs); not a refutation of all energy/DSM methods. No new safety filter.','cases',cell2table(rows,'VariableNames',{'EnergyLevel','Azimuth','Contained','GeometryLower','BodyLower','CableLower','TensionThrustMin','BoundaryEnergy','MinEnergyDerivative','MaxEnergyDerivative','AnalyticDerivative','AllInputsOutward','COMRadius'}));
end

function rad=allbox_radius21(x,P,H)
% Uniform comparison bound, any measurable physical input in the full box.
% Exact unit-manifold trajectories, fixed x0. Rate bounds follow energy and cable equations.
w=norm(x(5:7));wc=norm(x(17:19));J=P.J(:);wm=sqrt(max(J)/min(J))*w+H*sqrt(3)/min(J);cm=wc+20*H/(P.m*P.cableL);
A=comparison19(x,[0;max(0,wm-w);0;0;0;max(0,cm-wc)],[20;0;0;0],P);
% Maximum block norm at x0, convex function of affine physical input -> vertices.
f=zeros(6,1);for k=0:15,b=double(bitget(uint16(k),1:4));u=[20*b(1);(2*b(2:4)-1)'];f=max(f,blocknorm(CBF_COMMON_MODEL(x,u,P)));end
E=expm([A f;zeros(1,7)]*H);rad=max(0,E(1:6,7))+1e-12;
end
function [v,ini]=stage_vec21(x,rad,Tr,dr,w,P,pl,o,mode)
[gg,aa,tt]=i18all(x,rad,Tr,dr,w,P,pl,o,mode);
v=[gg(:,5,1);aa([2 4],1);tt(3,1)];l=gg(:,1:4,1);ini=[l(:);aa([1 3],1);tt(1:2,1)];
end
function r=sd_vertex_rows21(P)
% Full-box, one-hold SD certificate: no future input sequence or ODE in selector.
% A single common reachable enclosure, 8 affine stage vertex lower bounds.
% Offline-like diagnostic cost includes construction; this is NOT a realtime claim.
sc=common_cases16(P);G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;T=(P.m+P.mL)*P.gravity;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,15);bad=false;S=[100;.42725;.57001];
for H=[.005 .01 .025 .05]
 lo=[-2*T/H^2;-1;-1];hi=[2*(20-T)/H^2;1;1];V=zeros(3,8);
 for k=0:7,b=double(bitget(uint8(k),1:3))';V(:,k+1)=lo+(hi-lo).*b;end
 for k=1:size(sc,1)
  x=sc{k,2};parts=sc{k,4};un=sc{k,3};nom=min(hi,max(lo,[2*(min(20,max(0,un(1)))-T)/H^2;un(2:3)]));pl=makeplanes(x,P,G,parts,o);
  for mm={'SHIFT_CT','COM_CT'}
   mode=mm{1};tm=tic;rad=allbox_radius21(x,P,H);Tr=[0 20];dr=H*[lo(1) hi(1)];
   [~,ini]=stage_vec21(x,zeros(6,1),[T T],[0 0],zeros(3,1),P,pl,o,mode);L=[];PV=[];
   for j=1:8
    [b,~]=stage_vec21(x,rad,Tr,dr,V(:,j),P,pl,o,mode);L(:,j)=b; %#ok<AGROW>
   end
   setup=1000*toc(tm);
   for j=1:8
    [b,~]=stage_vec21(x,zeros(6,1),[T T],[0 0],V(:,j),P,pl,o,mode);PV(:,j)=b; %#ok<AGROW>
   end
   finite=all(isfinite([L(:);PV(:);ini(:)]));assert(finite);err=0;
   % Point-affinity check for independent input combinations; also check common lower bound.
   for j=1:3
    a=rand(8,1);a=a/sum(a);w=V*a;[b,~]=stage_vec21(x,zeros(6,1),[T T],[0 0],w,P,pl,o,mode);
    err=max(err,max(abs(b-PV*a)./(1+abs(b))));bad=bad||any(b<L*a-1e-7*(1+abs(b)));
   end
   bad=bad||err>1e-7;solveStart=tic;scale=max(1,max(abs(L),[],2));Ln=L./scale;W=V./S;W=W/max(1,norm(W,'fro'));target=(nom./S)/max(1,norm(V./S,'fro'));
   % Convex combination covers entire box; rows are certified sufficient conditions.
   % Small strictly convex regularizer on barycentric coordinates for numerical solver.
   tq=tic;[a,~,flag]=quadprog(2*(W'*W+1e-10*eye(8)),-2*W'*target,-Ln,-o.margin./scale,ones(1,8),1,zeros(8,1),ones(8,1),[],qopt);ms=1000*toc(tq);
   cand=false;cert=false;reserve=NaN;phys=NaN;odeMin=NaN;renew=NaN;
   if flag>0&&~isempty(a)&&all(isfinite(a))&&min(a)>=-1e-9&&abs(sum(a)-1)<=1e-9
    a=max(0,a);a=a/sum(a);w=V*a;reserve=min(L*a);cand=reserve>=o.margin&&all(w>=lo-1e-9&w<=hi+1e-9);cert=cand&&min(ini)>=o.margin;
   end
   online=setup+1000*toc(solveStart);
   if cand
     % Independent actual candidate tube and ODE diagnostics; not part of online timer.
     bt=stage_tube18(x,T,0,w,P,H,parts,o,mode);phys=bt.physical;renew=bt.renew;
     [~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[T+.5*w(1)*t*t;w(2:3);0],P),linspace(0,H,11),x,odeset('RelTol',1e-11,'AbsTol',1e-14));odeMin=inf;
     for j=1:size(X,1),t=(j-1)*H/(size(X,1)-1);[v,~]=stage_vec21(X(j,:)',zeros(6,1),repmat(T+.5*w(1)*t*t,1,2),repmat(w(1)*t,1,2),w,P,pl,o,mode);odeMin=min(odeMin,min(v));end
     bad=bad||odeMin< -1e-6;
   end
   % Body/cable energy and tension stage rows are included in L. A valid
   % fixed-plane certificate plus lower initial stages implies interval physical safety.
   % Next step feasible input existence has NOT been established.
   rows(end+1,:)={H,sc{k,1},mode,setup,ms,online,min(ini),min(max(L,[],2)),flag,cand,cert,reserve,phys,renew,odeMin}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Nonpredictive sampled-data HOCBF: full physical hold-input box, common exact-model first-exit comparison envelope, fixed-plane affine final-stage vertex lower bounds and barycentric QP. Initial lower stages required; all geometry, angle, tension and input simultaneously. Very conservative; candidate failure not physical infeasibility. No next-step feasibility theorem, no directed rounding. Construction and QP time both counted; separate ODE diagnostic.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Method','BuildMs','QPms','OnlineMs','InitialMin','BestIndividualLower','QPFlag','Candidate','IntervalCertificate','RobustReserve','IndependentPhysicalLower','RenewLower','ODEStageMin'}));
end

function r=local_soc21(P)
% Nonpredictive one-step invariant-set filter. Compare old triangle-norm QP
% with exact linear endpoint norm SOC plus the SAME nonlinear remainder.
% Offline local-set design only; no nominal trajectory or future input sequence.
assert(exist('coneprog','file')~=0,'CBFMethod:ConeprogRequired');o=opts();o.margin=1e-7;Ggeo=CBF_COMMON_GEOMETRY(P);
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);sopt=optimoptions('coneprog','Display','none');rows=cell(0,20);bad=false;accepted=0;
for H=[.01 .025 .05]
 c=improved_local_set(P,H,[0;0;2]);R=c.R;U=c.inputFactors*R;assert(c.passed&&all(U>0));ix={1:3,4:6,7:9,10:12,13:14,15:16};
 D=H*expm(abs(c.A)*H)*abs(c.B);G=zeros(6,4);for i=1:6,for j=1:4,G(i,j)=norm(D(ix{i},j))*U(j);end,end
 Ge=vecnorm(c.C*c.Bd,2,1).*U';weight=([.1;1;1;1].*U);weight=weight/max(weight);W=diag(weight);Q=W'*W;
 vl=max(-1,([0;-1;-1;-1]-c.u0)./U);vh=min(1,([20;1;1;1]-c.u0)./U);
 for kk=1:6
  p=[.5*mod(kk,3);.4*floor(kk/3);2];parts=[obs([4;0;3],.4),obs([0;-4;3],.4)];
  v=randn(16,1);z=c.C\(v/norm(v))*R*(.4+.09*kk);x=unchart(z,p);
  [yes,ratio,clear]=translated_terminal15(x,zeros(6,1),c,P,parts,o,p);assert(yes);
  for j=1:4
   z=chart(x,p);s=norm(c.C*z);vb=c.K*z./U;m=c.blockFactors*R-c.linearBlock*s-c.blockGain*R^2;
   ecap=R-c.endpointGain*R^2;me=ecap-norm(c.C*(c.Ad+c.Bd*c.K)*z);pad=1e-9*R;
   witness=all(m>pad)&&me>pad&&all(vb>=vl&vb<=vh)&&s<=R;bad=bad||~witness;
   if ~witness,break;end
   % Same certified tube and amplitude limits, different endpoint relaxation.
   A=[eye(4),-eye(4);-eye(4),-eye(4);zeros(6,4),G];b=[vb;-vb;m-pad];
   Ac=[A;zeros(1,4),Ge];bc=[b;me-pad];sc=max(1e-12,max(max(abs(Ac),[],2),abs(bc)));Ac=Ac./sc;bc=bc./sc;
   vn=[.9*sin(j+kk);.9*cos(j);.9*sin(2*j);.9*cos(2*j+kk)];if mod(kk,2)==0,vn=3*vn;end
   nom=c.u0+U.*vn;
   tq=tic;[y,~,fq]=quadprog(blkdiag(2*Q,zeros(4)) ,[-2*Q*vn;zeros(4,1)],Ac,bc,[],[],[vl;zeros(4,1)],[vh;2*ones(4,1)],[],qopt);qms=1000*toc(tq);
   ts=tic;sc=max(1e-12,max(max(abs(A),[],2),abs(b)));As=[A./sc,zeros(size(A,1),1)];bs=b./sc;
   soc(1)=secondordercone([c.C*c.Bd*diag(U)/R,zeros(16,5)],-c.C*c.Ad*z/R,zeros(9,1),-(ecap-pad)/R);
   soc(2)=secondordercone([W,zeros(4,5)],W*vn,[zeros(8,1);1],0);
   [ys,~,fs]=coneprog([zeros(8,1);1],soc,As,bs,[],[],[vl;zeros(4,1);0],[vh;2*ones(4,1);inf],sopt);sms=1000*toc(ts);
   vq=[];vs=[];qok=false;sok=false;objq=NaN;objs=NaN;endq=NaN;ends=NaN;
   if fq>0&&~isempty(y)&&all(isfinite(y)),vq=y(1:4);qok=all(vq>=vl&vq<=vh)&&all(G*abs(vq-vb)<=m)&&Ge*abs(vq-vb)<=me;objq=norm(W*(vq-vn));endq=norm(c.C*(c.Ad*z+c.Bd*(U.*vq)))/R;end
   if fs>0&&~isempty(ys)&&all(isfinite(ys)),vs=ys(1:4);sok=all(vs>=vl&vs<=vh)&&all(G*abs(vs-vb)<=m)&&norm(c.C*(c.Ad*z+c.Bd*(U.*vs)))<=ecap;objs=norm(W*(vs-vn));ends=norm(c.C*(c.Ad*z+c.Bd*(U.*vs)))/R;end
   % Verify any accepted candidate in the original dynamics; no claim on solver failures.
   er=NaN;phys=NaN;invariant=false;
   if sok
    u=c.u0+U.*vs;assert(all(u>=[0;-1;-1;-1]&u<=[20;1;1;1]));
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),x,odeset('RelTol',1e-12,'AbsTol',1e-14));pl=makeplanes(x,P,Ggeo,parts,o);phys=inf;
    for l=1:size(X,1),phys=min(phys,min(gaps(X(l,:)',zeros(6,1),u,P,Ggeo,pl,o)));end
    x=X(end,:)';er=norm(c.C*chart(x,p))/R;invariant=er<=1+1e-6&&phys>=-1e-8;bad=bad||~invariant;accepted=accepted+1;
   end
   rows(end+1,:)={H,kk,j,s/R,clear,witness,qok,sok,fq,fs,qms,sms,objq,objs,endq,ends,er,phys,invariant,norm(nom-c.u0)}; %#ok<AGROW>
   if ~sok,break;end
  end
 end
end
r=struct('passed',~bad&&accepted>0,'scope','Nonpredictive local invariant-state filter; no stored plan. Same proven local amplitude and intersample nonlinear remainder bounds as improved_local_set. Compare triangle-relaxed QP to direct linear endpoint 2-norm SOCP; fixed translated safe center per run. Exact-model real arithmetic conditional recursive guarantee INSIDE local set. Solver failure not physical infeasibility; no WCET or global claim. Times for solver path, not full flight loop.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Step','InitialRatio','PhysicalTubeLower','Witness','QPAccepted','SOCAccepted','QPFlag','SOCFlag','QPms','SOCms','QPObjective','SOCObjective','QPLinearEndpointRatio','SOCLinearEndpointRatio','ODEEndpointRatio','ODEPhysicalMin','InvariantObserved','NominalDelta'}));
end

function [V,rad,Tr,dr,L,ini]=sd_cell22(x,T,H,lo,hi,P,pl,o,mode)
% Common reach bound for all actual quadratic holds in THIS closed cell.
% The collection of cells covers the entire physical input box.
lo=lo(:);hi=hi(:);V=zeros(3,8);f=zeros(6,1);
Tr=[T+.5*H^2*min(0,lo(1)),T+.5*H^2*max(0,hi(1))];
dr=H*[min(0,lo(1)),max(0,hi(1))];
assert(Tr(1)>=-1e-12&&Tr(2)<=20+1e-12&&all(lo<=hi));
w=norm(x(5:7));wc=norm(x(17:19));J=P.J(:);tauMax=norm(max(abs(lo(2:3)),abs(hi(2:3))));
wm=sqrt(max(J)/min(J))*w+H*tauMax/min(J);cm=wc+Tr(2)*H/(P.m*P.cableL);
A=comparison19(x,[0;max(0,wm-w);0;0;0;max(0,cm-wc)],[Tr(2);0;0;0],P);
for k=0:7
 b=double(bitget(uint8(k),1:3))';V(:,k+1)=lo+(hi-lo).*b;
 % Physical thrust and torque box over the whole interval, not nu box.
 u=[Tr(1)+(Tr(2)-Tr(1))*b(1);V(2:3,k+1);0];
 f=max(f,blocknorm(CBF_COMMON_MODEL(x,u,P)));
end
E=expm([A f;zeros(1,7)]*H);rad=max(0,E(1:6,7))+1e-12;
[~,ini]=stage_vec21(x,zeros(6,1),[T T],[0 0],zeros(3,1),P,pl,o,mode);
L=[];
if all(lo==hi)
 v=stage_vec21(x,rad,Tr,dr,lo,P,pl,o,mode);L=repmat(v,1,8);
else
 for j=1:8
  v=stage_vec21(x,rad,Tr,dr,V(:,j),P,pl,o,mode);L(:,j)=v; %#ok<AGROW>
 end
end
end

function [accepted,lower,phys,odeMin]=sd_check22(x,T,H,w,P,pl,parts,o,mode)
% Independent numerical diagnostic only; acceptance uses analytic bounds.
[~,~,~,~,L,ini]=sd_cell22(x,T,H,w,w,P,pl,o,mode);
lower=min([L(:);ini]);accepted=lower>=o.margin;phys=NaN;odeMin=NaN;
if ~accepted,return;end
[~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[T+.5*w(1)*t*t;w(2:3);0],P),linspace(0,H,11),x,odeset('RelTol',1e-11,'AbsTol',1e-14));
G=CBF_COMMON_GEOMETRY(P);oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;else,oo.geometryMode=3;end
phys=inf;odeMin=inf;
for j=1:size(X,1)
 t=(j-1)*H/(size(X,1)-1);Tu=T+.5*w(1)*t*t;Td=w(1)*t;
 v=stage_vec21(X(j,:)',zeros(6,1),[Tu Tu],[Td Td],w,P,pl,o,mode);
 odeMin=min(odeMin,min(v));phys=min(phys,min(gaps(X(j,:)',zeros(6,1),[Tu;w(2:3);0],P,G,pl,oo)));
end
end

function r=sd_partition22(P)
% Offline diagnosis: 27 closed subboxes covering the entire admissible hold
% box. This is NOT a proposal to run 27 QPs every flight tick. No input is
% excluded from the domain; failure to certify a cell is not infeasibility.
sc=common_cases16(P);G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;T=(P.m+P.mL)*P.gravity;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);S=[100;.42725;.57001];rows=cell(0,23);detail=cell(0,12);bad=false;frac=.002;
for H=[.01 .025 .05]
 lo=[-2*T/H^2;-1;-1];hi=[2*(20-T)/H^2;1;1];cuts=[lo,frac*lo,frac*hi,hi];
 assert(all(all(diff(cuts,1,2)>0))&&all(cuts(:,1)==lo)&&all(cuts(:,end)==hi));
 for k=1:size(sc,1)
  x=sc{k,2};un=sc{k,3};parts=sc{k,4};pl=makeplanes(x,P,G,parts,o);
  nom=[2*(min(20,max(0,un(1)))-T)/H^2;min(1,max(-1,un(2:3)))];
  for mm={'SHIFT_CT','COM_CT'}
   mode=mm{1};[~,ini]=stage_vec21(x,zeros(6,1),[T T],[0 0],zeros(3,1),P,pl,o,mode);initial=min(ini);
   fullLower=NaN;singleLower=NaN;singleOK=false;pointMs=NaN;best=[];cost=inf;certifiedCells=0;potentialCells=0;built=0;nqp=0;buildMs=0;qpMs=0;tm=tic;
   if initial>=o.margin
    ts=tic;[A,b,~]=ct_cached20(x,T,P,H,parts,o,mode,nom,lo,hi);[wp,~,~]=joint_qp16(A,b,lo,hi,nom,S);
    if ~isempty(wp)
     [~,~,~,~,Lsingle]=sd_cell22(x,T,H,wp,wp,P,pl,o,mode);singleLower=min(Lsingle(:));singleOK=singleLower>=o.margin;
     if singleOK,best=wp;cost=norm((wp-nom)./S)^2;end
    end
    pointMs=1000*toc(ts);
    [~,~,~,~,LF]=sd_cell22(x,T,H,lo,hi,P,pl,o,mode);fullLower=min(max(LF,[],2));
    for i=1:3
     for j=1:3
      for l=1:3
       a0=[cuts(1,i);cuts(2,j);cuts(3,l)];a1=[cuts(1,i+1);cuts(2,j+1);cuts(3,l+1)];
       ts=tic;[V,rad,Tr,dr,L]=sd_cell22(x,T,H,a0,a1,P,pl,o,mode);ms=1000*toc(ts);buildMs=buildMs+ms;built=built+1;
       possible=min(max(L,[],2))>=o.margin;potentialCells=potentialCells+possible;ok=false;flag=0;co=NaN;
       if possible
        scale=max(1,max(abs(L),[],2));W=V./S;den=max(1,norm(W,'fro'));W=W/den;target=nom./S/den;
        ts=tic;[beta,~,flag]=quadprog(2*(W'*W+1e-12*eye(8)),-2*W'*target,-L./scale,-o.margin./scale,ones(1,8),1,zeros(8,1),ones(8,1),[],qopt);qpMs=qpMs+1000*toc(ts);nqp=nqp+1;
        if flag>0&&~isempty(beta)&&all(isfinite(beta))&&min(beta)>=-1e-9&&abs(sum(beta)-1)<=1e-9
         beta=max(0,beta);beta=beta/sum(beta);u=V*beta;
         ok=min(L*beta)>=o.margin&&all(u>=a0-1e-9&u<=a1+1e-9);
         if ok
          certifiedCells=certifiedCells+1;co=norm((u-nom)./S)^2;
          if co<cost,best=u;cost=co;end
         end
        end
       end
       % Lower bound is valid over the whole cell. Verify point-affinity and
       % interval bound at its midpoint independently of the QP decision.
       uv=(a0+a1)/2;v=stage_vec21(x,zeros(6,1),[T T],[0 0],uv,P,pl,o,mode);
       bad=bad||any(v<mean(L,2)-1e-7*(1+abs(v)))||any(~isfinite(L(:)));
       detail(end+1,:)={H,sc{k,1},mode,i,j,l,min(max(L,[],2)),max(rad),Tr(2)-Tr(1),ok,flag,co}; %#ok<AGROW>
      end
     end
    end
   end
   total=1000*toc(tm);found=~isempty(best);phys=NaN;odeMin=NaN;lower=NaN;du=nan(3,1);direct=false;
   if found
    % A subdivided-cell certificate is sufficient by barycentric proof,
    % even if a DIFFERENT independent bound cannot certify the same hold.
    [direct,lower,phys,odeMin]=sd_check22(x,T,H,best,P,pl,parts,o,mode);
    if ~direct
     [~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[T+.5*best(1)*t*t;best(2:3);0],P),linspace(0,H,11),x,odeset('RelTol',1e-11,'AbsTol',1e-14));
     odeMin=inf;phys=inf;oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;else,oo.geometryMode=3;end
     for jj=1:size(X,1)
      t=(jj-1)*H/(size(X,1)-1);Tu=T+.5*best(1)*t*t;Td=best(1)*t;
      v=stage_vec21(X(jj,:)',zeros(6,1),[Tu Tu],[Td Td],best,P,pl,o,mode);
      odeMin=min(odeMin,min(v));phys=min(phys,min(gaps(X(jj,:)',zeros(6,1),[Tu;best(2:3);0],P,G,pl,oo)));
     end
    end
    bad=bad||min([odeMin,phys])< -1e-6||any(best<lo-1e-9|best>hi+1e-9);du=best-nom;
   end
   if initial>=o.margin,bad=bad||built~=27;end
   rows(end+1,:)={H,sc{k,1},mode,initial,fullLower,singleLower,singleOK,built,potentialCells,certifiedCells,nqp,found,direct,lower,odeMin,phys,du(1)*.5*H^2,norm(du(2:3)),pointMs,buildMs,qpMs,total,cost}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Nonpredictive SD HOCBF diagnostic. Cover full physical hold box by 27 closed cells; common state, T and Td envelope per cell; same affine vertex certificate as REV021. Research angle energy stages, not identical to production cable Bernstein condition. Initial lower stages required. Candidate failure not physical infeasibility. Cell scan is offline diagnostic, NOT realtime filter, no recursive proof or directed rounding. Point candidate path separately timed.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Method','InitialMin','FullBoxBestIndividualLower','SingleCandidateLower','SingleCandidateCertified','CellsBuilt','CellsNotIndividuallyRejected','CellsCertified','QPs','Candidate','IndependentCellCertified','IndependentLower','ODEStageMin','ODEPhysicalMin','ThrustEndpointChange','TorqueChange','PointPathMs','CellBuildMs','CellQPms','ScanMs','Cost'}),'planCases',cell2table(detail,'VariableNames',{'Dt','Case','Method','CellI','CellJ','CellK','BestIndividualLower','MaxStateRadius','ThrustRange','Certified','QPFlag','Cost'}));
end

function c=metric_candidate22(P,H,p,kind)
% The certificate itself is unchanged: only K and the Lyapunov metric vary.
% The chosen feedback is held from each sample, not continuous feedback.
b=local_set(P,H,p);Q0=diag([4*ones(1,3),.5*ones(1,3),4*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);R0=diag([.2 1 1 1]);
if kind==1,c=improved_local_set(P,H,p);return;end
if kind==2
 Q=Q0;Q(7:9,7:9)=.1*Q(7:9,7:9);[K,S]=riccati(b.Ad,b.Bd,Q,R0);
elseif kind==3
 Q=Q0;Q(10:12,10:12)=4*Q(10:12,10:12);[K,S]=riccati(b.Ad,b.Bd,Q,R0);
elseif kind==4
 [K,S]=riccati(b.Ad,b.Bd,Q0,.1*R0);
elseif kind==5
 K=b.K;D=b.Ad+b.Bd*K;Q=diag([ones(1,6),.2*ones(1,3),2*ones(1,3),ones(1,4)]);
 if exist('dlyap','file')==2,S=dlyap(D',Q);else,S=reshape((eye(256)-kron(D',D'))\Q(:),16,16);end
 S=(S+S')/2;
else,error('CBFMethod:MetricKind','Unknown metric variant');end
assert(all(isfinite(S(:)))&&all(isfinite(K(:))));C=chol(S);Ci=C\eye(16);D=b.Ad+b.Bd*K;
b.K=K;b.S=S;b.C=C;b.contractionLinear=norm(C*D*Ci,2);b.inputFactors=vecnorm(K*Ci,2,2);
assert(b.contractionLinear<1,'CBFMethod:NoncontractiveMetric');
% Legacy global scalar-bound fields would be stale. The improved certifier
% recomputes its block/endpoint bounds using the new metric and feedback.
b.beta=NaN;b.tubeFactor=NaN;b.nonlinearGain=NaN;
c=improved_local_set(P,H,p,b);
end

function r=local_metric22(P)
% Offline redesign of a single nonpredictive invariant-state controller.
% Use one fixed K/metric per flight; not a per-tick method switch.
% Compare actual physical extents AND scaled inner radius, not R alone.
p=[0;0;2];o=opts();o.margin=1e-7;parts=[obs([4;0;3],.4),obs([0;-4;3],.4)];rows=cell(0,20);checks=cell(0,9);bestSets={};bad=false;
sc=[.05*ones(3,1);.2*ones(3,1);.1*ones(3,1);.1*ones(3,1);.05*ones(2,1);.2*ones(2,1)];
ix={1:3,4:6,7:9,10:12,13:14,15:16};names={'BASE','LQR_LOW_POS','LQR_HIGH_VEL','LQR_LOW_INPUT_WEIGHT','LYAP_METRIC'};
for mass=[.01 .14 .30]
 Q=P;Q.mL=mass;
 for H=[.01 .025 .05]
  best=[];bestScore=-inf;bestKind=0;ref=NaN;
  for k=1:5
   ts=tic;c=metric_candidate22(Q,H,p,k);ms=1000*toc(ts);Ci=c.C\eye(16);v=zeros(6,1);
   for j=1:6,v(j)=c.R*norm(Ci(ix{j},:),2);end
   score=c.R/norm(c.C*diag(sc),2);if k==1,ref=score;end
   [safe,~,physical]=translated_terminal15(unchart(zeros(16,1),p),zeros(6,1),c,Q,parts,o,p);
   valid=c.passed&&safe;bad=bad||~valid;
   if valid&&score>bestScore,best=c;bestScore=score;bestKind=k;end
   rows(end+1,:)={H,mass,names{k},valid,score,score/ref,v(1),v(2),v(3),v(4),v(5),v(6),c.contractionLinear,c.contractionBound,physical,ms,c.R*c.inputFactors(1),c.R*c.inputFactors(2),c.R*c.inputFactors(3),c.R*c.inputFactors(4)}; %#ok<AGROW>
  end
  if isempty(best),bad=true;continue;end
  % Independent ODE checks in extreme position/velocity/angle directions,
  % then actual 12-step sampled feedback without future input sequence.
  c=best;bestSets{end+1}=struct('P',Q,'H',H,'metric',names{bestKind},'certificate',c); %#ok<AGROW>
  Ci=c.C\eye(16);worst=0;mx=-inf;phys=inf;input=inf;cnt=0;G=CBF_COMMON_GEOMETRY(Q);
  for j=1:6
   [~,~,V]=svd(Ci(ix{j},:),'econ');z=Ci*V(:,1)*c.R*.99;x=unchart(z,p);
   for l=1:12
    z=chart(x,p);u=c.u0+c.K*z;input=min(input,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));pl=makeplanes(x,Q,G,parts,o);
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,Q),linspace(0,H,6),x,odeset('RelTol',1e-11,'AbsTol',1e-14));
    for t=1:size(X,1)
     zz=chart(X(t,:)',p);for b=1:6,mx=max(mx,norm(zz(ix{b}))-c.R*c.blockFactors(b));end
     phys=min(phys,min(gaps(X(t,:)',zeros(6,1),u,Q,G,pl,o)));
    end
    x=X(end,:)';worst=max(worst,norm(c.C*chart(x,p))/c.R);cnt=cnt+1;
   end
  end
  bad=bad||worst>1+1e-6||mx>1e-8||phys< -1e-8||input< -1e-8;
  checks(end+1,:)={H,mass,names{bestKind},bestScore/ref,c.positionRadius,worst,mx,phys,cnt}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Offline fixed feedback and metric redesign; same analytic blockwise first-exit and endpoint remainder proof for full nonlinear ZOH chart. Compare normalized inscribed radius in specified physical scaling and outer radii. All physical constraints certified for fixed safe center/static obstacles, exact model, real arithmetic. Finite ODE cross-check not proof. No online prediction or gain switching. Not global safety or SOS synthesis.','selectedSets',{bestSets},'cases',cell2table(rows,'VariableNames',{'Dt','LoadMass','Metric','Certified','ScaledInnerRadius','InnerImprovement','AttitudeOuter','BodyRateOuter','PositionOuterM','VelocityOuterMps','CableDirectionOuter','CableRateOuter','LinearContraction','NonlinearContractionUpper','PhysicalLower','OfflineMs','ThrustDeltaCap','TorqueXCap','TorqueYCap','TorqueZCap'}),'planCases',cell2table(checks,'VariableNames',{'Dt','LoadMass','SelectedMetric','InnerImprovement','PositionOuterM','ODEMaxEndpointRatio','ODEBlockExcess','ODEPhysicalMin','Steps'}));
end


% REV023: all new online tests use the caller's sampling period H.
function r=sd_tight_qp23(P,H)
% Full-box point QP with candidate-specific interval tightening. A tightened
% row is ONLY a proposal, not a certificate for all inputs. Acceptance is
% the final actual-hold enclosure. No prediction beyond one hold.
sc=common_cases16(P);G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;T=(P.m+P.mL)*P.gravity;
lo=[-2*T/H^2;-1;-1];hi=[2*(20-T)/H^2;1;1];S=[100;.42725;.57001];
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,34);trace=cell(0,9);bad=false;cnt=0;
for k=1:size(sc,1)
 x=sc{k,2};un=sc{k,3};parts=sc{k,4};
 for mm={'SHIFT_CT','COM_CT'}
  mode=mm{1};tm=tic;tb=tic;pl=makeplanes(x,P,G,parts,o);nom=min(hi,max(lo,[2*(min(20,max(0,un(1)))-T)/H^2;un(2:3)]));[b,ini]=stage_vec21(x,zeros(6,1),[T T],[0 0],zeros(3,1),P,pl,o,mode);
  A=zeros(numel(b),3);for j=1:3,ej=zeros(3,1);ej(j)=S(j);A(:,j)=(stage_vec21(x,zeros(6,1),[T T],[0 0],ej,P,pl,o,mode)-b)/S(j);end
  setup=1000*toc(tb);initial=min(ini);pad=o.margin*ones(size(b));accepted=false;firstOK=false;flag=0;count=0;qptime=0;certtime=0;best=[];lower=NaN;firstLower=NaN;pointErr=NaN;lastLower=NaN;lastPoint=NaN;budget=1000*H;beforeDeadline=false;
  if initial>=o.margin
   for j=1:3
    % Do not start another candidate after the deadline. This is NOT a WCET
    % or preemption guarantee; every overrun is recorded and rejected.
    if 1000*toc(tm)>=budget,break;end
    tq=tic;[w,flag]=point_qp20(A,b-pad,lo,hi,nom,S,qopt);qptime=qptime+1000*toc(tq);
    if isempty(w),break;end
    tc=tic;[~,~,~,~,LL]=sd_cell22(x,T,H,w,w,P,pl,o,mode);certtime=certtime+1000*toc(tc);L=LL(:,1);count=count+1;
    point=stage_vec21(x,zeros(6,1),[T T],[0 0],w,P,pl,o,mode);pointErr=max(abs(point-(A*w+b))./(1+abs(point)));bad=bad||pointErr>1e-7;
    lastLower=min(L);lastPoint=min(point);ok=all(isfinite(L))&&lastLower>=o.margin&&all(w>=lo&w<=hi);
    elapsed=1000*toc(tm);trace(end+1,:)={H,sc{k,1},mode,j,lastPoint,lastLower,ok,elapsed,max(pad)}; %#ok<AGROW>
    if j==1,firstOK=ok;firstLower=lastLower;end
    if ok,accepted=true;best=w;lower=lastLower;beforeDeadline=elapsed<budget;break;end
    if any(~isfinite(L)),break;end
    % Candidate-specific deterioration, used only to generate next proposal.
    % All QPs retain the ENTIRE physical hold box.
    pad=max(pad,o.margin+max(0,point-L));
   end
  end
  online=1000*toc(tm);deadlineOK=accepted&&beforeDeadline&&online<budget;phys=NaN;odeMin=NaN;renew=NaN;du=nan(3,1);reserve=NaN;group=nan(1,9);
  if accepted
   % Independent ODE diagnostics excluded from online timing.
   [~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[T+.5*best(1)*t*t;best(2:3);0],P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-14));
   oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;else,oo.geometryMode=3;end
   odeMin=inf;phys=inf;group=inf(1,9);reserve=inf;
   for j=1:size(X,1)
    t=(j-1)*H/(size(X,1)-1);Tu=T+.5*best(1)*t*t;Td=best(1)*t;u=[Tu;best(2:3);0];
    v=stage_vec21(X(j,:)',zeros(6,1),[Tu Tu],[Td Td],best,P,pl,o,mode);g=gaps(X(j,:)',zeros(6,1),u,P,G,pl,oo);
    odeMin=min(odeMin,min(v));phys=min(phys,min(g));group=min(group,group_min16(g,pl));reserve=min(reserve,min([u-[0;-1;-1;-1];[20;1;1;1]-u]));
   end
   % Renewal is a separate diagnostic, not a recursive feasibility proof.
   bt=stage_tube18(x,T,0,best,P,H,parts,o,mode);renew=bt.renew;
   du=best-nom;bad=bad||odeMin< -1e-6||phys< -1e-6||reserve< -1e-9;cnt=cnt+1;
  end
  rows(end+1,:)=[{H,sc{k,1},mode,initial,firstOK,firstLower,accepted,deadlineOK,count,flag,lower,lastLower,lastPoint,setup,qptime,certtime,online,online>=budget,online> .2*budget,odeMin,phys,renew,du(1)*.5*H^2,norm(du(2:3)),reserve},num2cell(group)]; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Nonpredictive SD HOCBF. At most three full physical-box QP proposals, actual one-hold final-stage interval lower bounds, all initial lower stages and all geometry, ground, angle-energy, tension, input constraints. Candidate-specific tightening is NOT a global affine certificate. No recursive guarantee, no WCET or directed rounding. Timing includes row assembly, QPs and candidate verification; ODE and renewal diagnostics excluded. Research angle stages, not identical to production cable Bernstein constraint. Deadline misses rejected for online acceptance, not a runtime safety fallback.','certifiedCount',cnt,'cases',cell2table(rows,'VariableNames',{'Dt','Case','Method','InitialMin','FirstCertified','FirstLower','IntervalCertified','BeforeDeadline','CandidateCount','QPFlag','FinalLower','LastLower','LastPoint','BuildMs','QPms','CertMs','OnlineMs','DeadlineMiss','TwentyPercentMiss','ODEStageMin','ODEPhysicalMin','RenewLower','ThrustEndpointDelta','TorqueDelta','InputReserve','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}),'planCases',cell2table(trace,'VariableNames',{'Dt','Case','Method','Attempt','PointMin','IntervalLower','Certified','ElapsedMs','TighteningMax'}));
end

function r=local_union23(P,H)
% State-only union of translated nonlinear sampled invariant sets. There is
% no future input sequence. A center is a membership witness, not a change
% of plant coordinates or a different CBF. Retain the previous safe witness
% unless a newly selected one passes BOTH chart membership and clearance.
o=opts();o.margin=1e-7;p0=[0;0;2];t0=tic;c=metric_candidate22(P,H,p0,2);offline=1000*toc(t0);assert(c.passed);
R=c.R;U=c.inputFactors*R;assert(all(U>0));ix={1:3,4:6,7:9,10:12,13:14,15:16};
D=H*expm(abs(c.A)*H)*abs(c.B);G=zeros(6,4);for i=1:6,for j=1:4,G(i,j)=norm(D(ix{i},j))*U(j);end,end
vl=max(-1,([0;-1;-1;-1]-c.u0)./U);vh=min(1,([20;1;1;1]-c.u0)./U);
W=diag([.1;1;1;1].*U);W=W/max(diag(W));ecap=R-c.endpointGain*R^2;pad=1e-9*R;
parts=[obs([4;0;3],.4),obs([0;-4;3],.4)];Ggeo=CBF_COMMON_GEOMETRY(P);sopt=optimoptions('coneprog','Display','none');
centers=[0 1.2 -1.5 0 3;0 .7 1.1 0 0;2 2.1 1.2 .552 3];rows=cell(0,34);bad=false;accepted=0;
for kk=1:size(centers,2)
 p=centers(:,kk);d=zeros(16,1);d(10)=1;d(5)=.2;d(13)=.1;z=c.C\(d/norm(d))*R*.55;x=unchart(z,p);
 fixedRatio=norm(c.C*chart(x,p0))/R;
 for j=1:12
  tm=tic;[newOK,~,~,pn]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);if newOK,p=pn;end
  [member,ratio,clear]=translated_terminal15(x,zeros(6,1),c,P,parts,o,p);z=chart(x,p);s=norm(c.C*z);vb=c.K*z./U;
  m=c.blockFactors*R-c.linearBlock*s-c.blockGain*R^2;
  witness=member&&all(m>pad)&&norm(c.C*(c.Ad+c.Bd*c.K)*z)<ecap-pad&&all(vb>=vl&vb<=vh);
  if ~witness,bad=true;break;end
  % Normal and deliberately large nominal requests; physical unit weighting.
  if mod(j,3)==0,nom=[0;1;-1;.5];elseif mod(j,3)==1,nom=c.u0+U.*[.8;-.8;.5;-.4];else,nom=[20;-.8;.6;-1];end
  vn=(nom-c.u0)./U;A=[eye(4),-eye(4);-eye(4),-eye(4);zeros(6,4),G];b=[vb;-vb;m-pad];sc=max(1e-12,max(max(abs(A),[],2),abs(b)));As=[A./sc,zeros(size(A,1),1)];bs=b./sc;
  ts=tic;soc(1)=secondordercone([c.C*c.Bd*diag(U)/R,zeros(16,5)],-c.C*c.Ad*z/R,zeros(9,1),-(ecap-pad)/R);
  % Scale objective cone to avoid huge coefficients from large nominal requests.
  fscale=max(1,norm(W*vn));soc(2)=secondordercone([W/fscale,zeros(4,5)],W*vn/fscale,[zeros(8,1);1],0);
  [ys,~,flag]=coneprog([zeros(8,1);1],soc,As,bs,[],[],[vl;zeros(4,1);0],[vh;2*ones(4,1);inf],sopt);sms=1000*toc(ts);
  sok=false;v=vb;
  if flag>0&&~isempty(ys)&&all(isfinite(ys))
   vv=ys(1:4);sok=all(vv>=vl&vv<=vh)&&all(G*abs(vv-vb)<=m)&&norm(c.C*(c.Ad*z+c.Bd*(U.*vv)))<=ecap;
   if sok,v=vv;end
  end
  % Same invariant-set filter's certified witness, not a method switch.
  u=c.u0+U.*v;endpointUpper=(norm(c.C*(c.Ad*z+c.Bd*(U.*v)))+c.endpointGain*R^2)/R;
  tubeOK=all(G*abs(v-vb)<=m)&&all(v>=vl&v<=vh)&&endpointUpper<=1;
  online=1000*toc(tm);bad=bad||~tubeOK;accepted=accepted+tubeOK;
  % Independent simulation, not used to establish membership or certify u.
  [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),x,odeset('RelTol',1e-12,'AbsTol',1e-14));
  pl=makeplanes(x,P,Ggeo,parts,o);gmin=inf(numel(pl)+3,1);ex=-inf;
  for l=1:size(X,1),gmin=min(gmin,gaps(X(l,:)',zeros(6,1),u,P,Ggeo,pl,o));zz=chart(X(l,:)',p);for a=1:6,ex=max(ex,norm(zz(ix{a}))-c.blockFactors(a)*R);end,end
  x=X(end,:)';er=norm(c.C*chart(x,p))/R;reserve=min([u-[0;-1;-1;-1];[20;1;1;1]-u]);bad=bad||er>1+1e-6||ex>1e-8||min(gmin)<-1e-8||reserve< -1e-9;
  [post,~,~,~]=translated_terminal15(x,zeros(6,1),c,P,parts,o,p);bad=bad||~post;
  rows(end+1,:)=[{H,kk,j,fixedRatio,ratio,newOK,clear,witness,sok,flag,~sok,tubeOK,endpointUpper,er,min(gmin),reserve,post,online,sms,online>=1000*H,online>200*H,norm((u-nom).*[.1;1;1;1]),abs(u(1)-c.u0(1)),norm(u(2:4)),ex},num2cell(group_min16(gmin,pl))]; %#ok<AGROW>
 end
end
% Nonmembership checks: these are rejected witnesses, not global
% infeasibility proofs. A colliding hover cannot be a safe union member.
x=hover(P);x(8:10)=[4;0;3];[collision,~,~,~]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);
x=hover(P);x(11)=.5;[fast,~,~,~]=translated_terminal15(x,zeros(6,1),c,P,parts,o,[]);
bad=bad||collision||fast;
r=struct('passed',~bad&&accepted==size(centers,2)*12,'scope','Nonpredictive translated local invariant-set union. Online analytic least-squares center proposal, accepted only after all physical tube clearance and membership checks, otherwise retain certified center. Same local SOCP and certified feedback witness, exact-model real arithmetic, no future input sequence. Position translation expands position domain but NOT velocity/attitude radii; conservative input amplitudes retained. Deadline measurements only, no WCET, no directed rounding, no global proof.','offlineMs',offline,'certificate',c,'collisionRejected',~collision,'fastWitnessRejected',~fast,'cases',cell2table(rows,'VariableNames',{'Dt','Case','Step','FixedOriginInitialRatio','CurrentRatio','NewCenterAccepted','CenterClearance','Witness','SOCAccepted','SOCFlag','WitnessUsed','TubeCertified','EndpointUpperRatio','ODEEndpointRatio','ODEPhysicalMin','InputReserve','PostMembership','OnlineMs','SOCms','DeadlineMiss','TwentyPercentMiss','NominalError','ThrustDelta','TorqueNorm','ODEBlockExcess','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}));
end

function kernel_path24()
% Use the installed production input kernel, not a copy or a relaxed substitute.
f=fileparts(fileparts(which('CBF_REAL_D2T_JET')));addpath(f,'-begin');
assert(strcmp(which('CBF_REAL_D2T_INPUT_KERNEL'),fullfile(f,'CBF_REAL_D2T_INPUT_KERNEL.m')),'CBFMethod:InputKernelPath');
end

function r=thrust_chain24(P,H)
kernel_path24();B=[0;20];T0=(P.m+P.mL)*P.gravity;rows=cell(0,11);bad=false;
% Old endpoint-only bounds can leave the next hold impossible. At exactly
% either thrust limit, outward terminal rate cannot be corrected by any
% finite acceleration without instantaneous box violation.
for j=1:2
 target=B(j);a=2*(target-T0)/H^2;rate=H*a;
 % Analytic endpoint instead of a rounded near-boundary value.
 Knext=CBF_REAL_D2T_INPUT_KERNEL(target,rate,H,B);
 oldSafe=true;outward=(j==1&&rate<0)||(j==2&&rate>0);
 bad=bad||~outward||Knext.ok;
 rows(end+1,:)={'ENDPOINT_ONLY',j,T0,0,a,target,rate,oldSafe,Knext.ok,0,NaN}; %#ok<AGROW>
end
% Actual input kernel certifies a quadratic hold and a next stopping hold.
% Independently check extrema and stop-set membership while carrying state.
for k=1:8
 T=2+16*(k-1)/7;q=(2*mod(k,2)-1)*.4*min(2*T/H,2*(20-T)/H);
 for j=1:16
  K=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,B);bad=bad||~K.ok;if ~K.ok,break;end
  % Choose non-boundary points so binary64 guards are not the test target.
  a=K.nu(1)+(.1+.8*mod(j,3)/2)*diff(K.nu);ok=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,B,a);
  [Tr,dr]=thrust_ranges24(T,q,a,H);Te=T+H*q+.5*H^2*a;qe=q+H*a;Kn=CBF_REAL_D2T_INPUT_KERNEL(Te,qe,H,B);
  margin=min([Tr(1);20-Tr(2);Te+H*qe/2;20-Te-H*qe/2]);
  bad=bad||~ok||~Kn.ok||margin< -1e-9||any(~isfinite(dr));
  rows(end+1,:)={'PRODUCTION_KERNEL',k,T,q,a,Te,qe,all(Tr>=0&Tr<=20),Kn.ok,j,margin}; %#ok<AGROW>
  T=Te;q=qe;
 end
end
r=struct('passed',~bad&&size(rows,1)==130,'scope','Exact-model quadratic thrust only: installed production Bernstein stopping kernel, carried T and Td, counterexamples to hold-only endpoint box. Not collision or attitude invariance; no motor bandwidth or WCET claim.','cases',cell2table(rows,'VariableNames',{'Mode','Case','T0','Td0','Nu','Tend','Tdend','HoldInBox','NextKernel','Step','MinReserve'}));
end

function [Tr,dr]=thrust_ranges24(T,Td,nu,H)
s=[0;H];if nu~=0,z=-Td/nu;if z>0&&z<H,s(end+1)=z;end,end
v=T+Td*s+.5*nu*s.^2;Tr=[min(v),max(v)];dr=sort(Td+nu*[0 H]);
end

function [F,last,initial,lambda]=stage_pack24(x,rad,Tr,dr,w,P,pl,o,mode)
[gg,aa,tt]=i18all(x,rad,Tr,dr,w,P,pl,o,mode);
F=[gg(:,5,1);aa([2 4],1);tt(3,1)];last=[gg(:,4,1);aa([1 3],1);tt(2,1)];
g=gg(:,1:4,1);initial=[g(:);aa([1 3],1);tt(1:2,1)];
lambda=[16*ones(size(gg,1),1);4;8;4];
end

function [L,valid]=hold_lower24(x,T,Td,H,w,P,pl,o,mode)
% Whole-hold bound with actual nonzero initial thrust rate and fixed torque.
% Original nonlinear unit-manifold trajectories; time-varying T stays in Tr.
L=[];valid=false;[Tr,dr]=thrust_ranges24(T,Td,w(1),H);
if any(~isfinite([Tr,dr]))||Tr(1)<0||Tr(2)>20||any(abs(w(2:3))>1),return;end
J=P.J(:);om=norm(x(5:7));wc=norm(x(17:19));
wm=sqrt(max(J)/min(J))*om+H*norm(w(2:3))/min(J);cm=wc+Tr(2)*H/(P.m*P.cableL);
A=comparison19(x,[0;max(0,wm-om);0;0;0;max(0,cm-wc)],[Tr(2);0;0;0],P);
% Convex norm of an affine vector field at initial x, maximum at endpoints.
f=max(blocknorm(CBF_COMMON_MODEL(x,[Tr(1);w(2:3);0],P)),blocknorm(CBF_COMMON_MODEL(x,[Tr(2);w(2:3);0],P)));
E=expm([A f;zeros(1,7)]*H);rad=max(0,E(1:6,7))+1e-12;
if any(~isfinite(rad))||max(rad)>1e4,return;end
L=stage_pack24(x,rad,Tr,dr,w,P,pl,o,mode);valid=all(isfinite(L));
end

function r=sd_integrated24(P,H)
% Independent fixed designs: strict final-stage vs integrated lower-stage.
% Both use same production thrust kernel, same research energy stages,
% same input objective, same candidate limit. No prediction beyond one hold.
kernel_path24();sc=common_cases16(P);G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;mg=(P.m+P.mL)*P.gravity;
% Additional actual thrust-rate states: no artificial rate reset on entry.
sc(end+1,:)={'positive_rate',hover(P),[mg;0;0;0],obs([4;0;3],.4)};
sc(end+1,:)={'negative_rate',hover(P),[mg;0;0;0],obs([4;0;3],.4)};
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);S=[100;.42725;.57001];
rows=cell(0,40);detail=cell(0,9);bad=false;accepted=0;
for k=1:size(sc,1)
 for mm={'SHIFT_CT','COM_CT'}
  mode=mm{1};
  for rule={'STRICT','INTEGRATED'}
   kind=rule{1};x=sc{k,2};un=sc{k,3};parts=sc{k,4};T=mg;Td=0;
   if k==9,Td=.25*min(2*T/H,2*(20-T)/H);elseif k==10,Td=-.25*min(2*T/H,2*(20-T)/H);end
   for step=1:3
    tm=tic;K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);pl=makeplanes(x,P,G,parts,o);zrad=zeros(6,1);
    [b,s0,ini,lam]=stage_pack24(x,zrad,[T T],[Td Td],zeros(3,1),P,pl,o,mode);
    initial=min(ini);threshold=lam*o.margin;
    if strcmp(kind,'INTEGRATED')
     % Solve exp(-lam H)*s0+(1-exp(-lam H))*L/lam >= margin.
     % expm1 avoids small-H cancellation; all coefficients in real arithmetic.
     threshold=lam.*(o.margin-exp(-lam*H).*s0)./(-expm1(-lam*H));
    end
    % For initial s0>=margin, strict final-stage sufficient set is a subset.
    if initial>=o.margin,bad=bad||any(threshold>lam*o.margin+1e-8);end
    ok=false;count=0;flag=0;w=[];lastL=NaN;lastF=NaN;terminalLB=NaN;stageLB=NaN;certMs=0;qpMs=0;
    if K.ok&&initial>=o.margin
     lo=[K.nu(1);-1;-1];hi=[K.nu(2);1;1];A=zeros(numel(b),3);
     for j=1:3,ej=zeros(3,1);ej(j)=S(j);A(:,j)=(stage_pack24(x,zrad,[T T],[Td Td],ej,P,pl,o,mode)-b)/S(j);end
     nom=min(hi,max(lo,[2*(min(20,max(0,un(1)))-T-H*Td)/H^2;un(2:3)]));pad=zeros(size(b));
     for j=1:3
      if 1000*toc(tm)>=1000*H,break;end
      tq=tic;[v,flag]=point_qp20(A,b-threshold-pad,lo,hi,nom,S,qopt);qpMs=qpMs+1000*toc(tq);
      if isempty(v),break;end
      tc=tic;[L,valid]=hold_lower24(x,T,Td,H,v,P,pl,o,mode);chain=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],v(1));certMs=certMs+1000*toc(tc);count=count+1;
      if ~valid||~chain,break;end
      f=A*v+b;actual=stage_pack24(x,zrad,[T T],[Td Td],v,P,pl,o,mode);bad=bad||max(abs(actual-f)./(1+abs(actual)))>1e-7;
      terminal=exp(-lam*H).*s0+(-expm1(-lam*H)).*L./lam;
      % Scalar comparison solution monotone in time, so minimum at an endpoint.
      interval=min(s0,terminal);lastL=min(L);lastF=min(actual);terminalLB=min(terminal);stageLB=min(interval);
      ok=all(L>=threshold)&&all(interval>=o.margin-1e-12);
      detail(end+1,:)={H,sc{k,1},mode,kind,step,j,lastL,stageLB,ok}; %#ok<AGROW>
      if ok,w=v;break;end
      % Candidate-specific margin only proposes next input; not a uniform row proof.
      pad=max(pad,max(0,actual-L)+1e-9);
     end
    end
    ms=1000*toc(tm);deadline=ok&&ms<1000*H;physical=NaN;odeLower=NaN;odeFinal=NaN;renew=NaN;Te=NaN;qe=NaN;next=false;du=NaN;tau=NaN;groups=nan(1,9);
    if ok
     accepted=accepted+1;[~,X]=ode45(@(t,y)CBF_COMMON_MODEL(y,[T+Td*t+.5*w(1)*t*t;w(2:3);0],P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-14));
     oo=o;if strcmp(mode,'SHIFT_CT'),oo.geometryMode=2;else,oo.geometryMode=3;end
     physical=inf;odeLower=inf;odeFinal=inf;groups=inf(1,9);
     for j=1:size(X,1)
      t=(j-1)*H/(size(X,1)-1);Tu=T+Td*t+.5*w(1)*t*t;dTu=Td+w(1)*t;u=[Tu;w(2:3);0];
      [vf,vl,il]=stage_pack24(X(j,:)',zrad,[Tu Tu],[dTu dTu],w,P,pl,o,mode);
      compare=exp(-lam*t).*s0+(-expm1(-lam*t)).*L./lam;
      bad=bad||any(vl<compare-1e-6*(1+abs(compare)))||min(il)< -1e-6;
      gg=gaps(X(j,:)',zrad,u,P,G,pl,oo);physical=min(physical,min(gg));groups=min(groups,group_min16(gg,pl));odeLower=min(odeLower,min(il));odeFinal=min(odeFinal,min(vf));
     end
     Te=T+H*Td+.5*H^2*w(1);qe=Td+H*w(1);Kn=CBF_REAL_D2T_INPUT_KERNEL(Te,qe,H,[0;20]);next=Kn.ok;
     xn=X(end,:)';pn=makeplanes(xn,P,G,parts,o);[~,~,inext]=stage_pack24(xn,zrad,[Te Te],[qe qe],zeros(3,1),P,pn,o,mode);renew=min(inext);
     du=Te-min(20,max(0,un(1)));tau=norm(w(2:3)-un(2:3));bad=bad||~next||physical< -1e-6;
    end
    rows(end+1,:)=[{H,sc{k,1},mode,kind,step,T,Td,K.ok,initial,ok,deadline,count,flag,lastL,lastF,terminalLB,stageLB,ms,qpMs,certMs,odeLower,odeFinal,physical,renew,Te,qe,next,du,tau,ms>=1000*H,ms>200*H},num2cell(groups)]; %#ok<AGROW>
    % Continuing is a diagnostic, never a proof of next-step feasibility.
    % No state reset, no unsafe candidate application after rejection or overrun.
    if ~deadline,break;end
    x=xn;T=Te;Td=qe;
   end
  end
 end
end
r=struct('passed',~bad&&accepted>0,'scope','One-hold integrated comparison lower bound on final lower stage; all lower stages initially nonnegative; fixed planes; actual quadratic thrust with carried rate and production stopping kernel. Research BQ/E energy barriers, not production cable Psi Bernstein certificate. Whole-hold comparison envelope in real arithmetic. QP margins propose only. Consecutive exact-model ODE probes, no general recursive joint feasibility theorem, no WCET or directed rounding.','cases',cell2table(rows,'VariableNames',{'Dt','Case','Geometry','Rule','Step','T0','Td0','InitialKernel','InitialMin','Certified','BeforeDeadline','Candidates','QPFlag','FinalLower','PointFinal','TerminalLastLower','IntervalLastLower','OnlineMs','QPms','CertMs','ODELowerMin','ODEFinalMin','ODEPhysicalMin','RenewMin','Tend','Tdend','NextKernel','ThrustEndpointError','TorqueCorrection','DeadlineMiss','TwentyPercentMiss','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}),'planCases',cell2table(detail,'VariableNames',{'Dt','Case','Geometry','Rule','Step','Attempt','FinalLower','LastLower','Certified'}));
end

function c=motion_certificate24(P,H)
% Translation is an exact symmetry. Remove position ONLY from the stabilizing
% chart, never from the plant or safety conditions. All 13 remaining free
% coordinates (including yaw) follow the exact reduced nonlinear dynamics.
assert(P.dstx==0&&P.dsty==0);[A0,B0]=hover_linear(P);ii=[1:6 10:16];A=A0(ii,ii);B=B0(ii,:);n=13;
F=[A B;zeros(4,n+4)];E=expm(F*H);Ad=E(1:n,1:n);Bd=E(1:n,n+1:end);
Q=diag([4*ones(1,3),.5*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);[K,S]=riccati(Ad,Bd,Q,diag([.2 1 1 1]));C=chol(S);Ci=C\eye(n);rho=norm(C*(Ad+Bd*K)*Ci,2);assert(rho<1);
% State-dependent physical input cap 2||K_i C^-1|| r for ALL candidates,
% not only the feedback witness. r is chosen jointly in the online SOCP.
kg=2*vecnorm(K*Ci,2,2);ix={1:3,4:6,7:9,10:11,12:13};N=20;Z=expm(abs(A)*H);Db=Z*abs((A+B*K)*Ci);
lin=zeros(5,1);Gend=zeros(1,5);Gb=zeros(5);Gu=zeros(5,4);
for l=0:N
 E=expm(F*(H*l/N));D=(E(1:n,1:n)+E(1:n,n+1:end)*K)*Ci;
 for j=1:5,lin(j)=max(lin(j),norm(D(ix{j},:),2));Gend(j)=max(Gend(j),norm(C*E(1:n,ix{j}),2));end
end
D=H*Z*abs(B);
for j=1:5
 lin(j)=lin(j)+H/(2*N)*norm(Db(ix{j},:),'fro');
 Gend(j)=H*(Gend(j)+H/(2*N)*norm(abs(C)*Z*abs(A(:,ix{j})),'fro'));
 for l=1:5,Gb(j,l)=H*norm(Z(ix{j},ix{l}),2);end
 for l=1:4,Gu(j,l)=norm(D(ix{j},l));end
end
% Block residual bounds derived directly from original quaternion/cable
% equations on ||a||,||q_xy||<=.5. r includes every proposed input amplitude.
M=P.m+P.mL;L=P.cableL;mg=M*P.gravity;J=P.J(:);best=0;
for f=[1.01 1.03 1.05 1.1 1.2 1.5 2]
 k=f*lin;a=k(1);w=k(2);q=k(4);wc=k(5);U=kg(1);
 coef=[.75*a*w;(max(J)-min(J))/min(J)*w*w; ...
 (U*q+20*q*q+40*(a+q)^2+4*P.m*L*wc^2)/M; ...
 1.5*q*wc;(20*(5*a*a+q*q+4*q*a)+2*U*(q+a))/(P.m*L)];
 g=Gb*coef;ge=Gend*coef;
 cap=min([(k-lin)./max(g,1e-100);(1-rho)/max(ge,1e-100);.5/a;.5/q;min(mg,20-mg)/kg(1);1./kg(2:4)]);
 R=.5*cap;if R>best,best=R;kk=k;gain=g;endGain=ge;co=coef;end
end
R=best;assert(R>0);o=opts();a=kk(1);w=kk(2);q=kk(4);wc=kk(5);cl=P.m*L/(2*M*P.gravity);
for j=1:40
 Tlo=mg-kg(1)*R;Dupper=-1+2*((a+q)*R)^2;
 margins=[1-2*(a*R)^2-cosd(o.bodyDeg)-o.bodyRatePenalty*(w*R)^2;1-(q*R)^2-cosd(o.cableDeg)-cl*(2*wc*R)^2;P.mL/M*Tlo*(-Dupper)-o.tensionMin];
 if min(margins)>o.margin&&Tlo>0&&Dupper<0,break;end;R=R/2;
end
rb=rho+endGain*R;dispGain=H*kk(3);shapeGain=2*L*kk(4);ell=1.01*max(dispGain/(1-rb),dispGain+shapeGain);
assert(rb<1&&R>0&&all(lin+gain*R<kk)&&min(margins)>o.margin&&Tlo>0&&Dupper<0);
c=struct('A',A,'B',B,'Ad',Ad,'Bd',Bd,'K',K,'C',C,'R',R,'rho',rho,'rhoBound',rb,'kg',kg,'U',kg*R,'k',kk,'linear',lin,'gain',gain,'endGain',endGain,'Gu',Gu,'coef',co,'ell',ell,'dispGain',dispGain,'shapeGain',shapeGain,'u0',[mg;0;0;0],'margins',margins,'extent',cellfun(@(j)R*norm(Ci(j,:),2),ix),'ix',{ix});
end

function z=motion_chart24(x)
z=[x(2:7);x(11:13);x(14:15);x(17:18)];
end
function x=motion_unchart24(z,p)
x=unchart([z(1:6);zeros(3,1);z(7:13)],p);
end
function d=clearance24(p,q,P,parts,o,G)
% Exact sphere/capsule gaps for spherical obstacles, conservative outer
% spheres for ellipsoids. As a function of p at FIXED q, every entry is
% 1-Lipschitz. Actual-vs-vertical shape difference <= L||q+e3||.
a=p-P.cableL*q;v=p-a;d=[inf;inf;inf;a(3)-G.droneSafetyRadius-o.groundZ;min(a(3),p(3))-G.cableSafetyRadius-o.groundZ;p(3)-G.loadSafetyRadius-o.groundZ];
for j=1:numel(parts)
 b=parts(j);cc=b.center(:);
 if strcmp(char(b.kind),'sphere'),r=b.params.radius;elseif strcmp(char(b.kind),'ellipsoid'),r=max(b.params.axes);else,error('CBFMethod:ObstacleKind');end
 t=min(1,max(0,dot(cc-a,v)/dot(v,v)));d(1:3)=min(d(1:3),[norm(a-cc)-G.droneSafetyRadius-r;norm(a+t*v-cc)-G.cableSafetyRadius-r;norm(p-cc)-G.loadSafetyRadius-r]);
end
end

function [ok,res,endUB]=motion_gate24(c,z,d,v,r)
% A candidate passes ONLY the sufficient analytic inequalities. No ODE.
s=norm(c.C*z);U=c.U;vb=c.K*z./U;du=U.*v;endUB=norm(c.C*(c.Ad*z+c.Bd*du))+c.endGain*r*r;
res=[r-s;c.R-r;r/c.R-abs(v); ...
 (c.k-.1*(c.k-c.linear))*r-c.linear*s-c.Gu*(U.*abs(v-vb))-c.gain*r*r; ...
 d-(c.dispGain+c.shapeGain)*r;c.R-endUB;d-c.dispGain*r-c.ell*endUB; ...
 c.u0+du-[0;-1;-1;-1];[20;1;1;1]-c.u0-du];
ok=all(isfinite(res))&&all(res>=0);
end

function [u,r,accepted,witnessOK,flag,ms,endUB,res]=motion_select24(c,z,d,nom,sopt)
% ONE SOCP over all 4 physical inputs + tube amplitude r. No future inputs.
% v=du/U, a>=abs(v-vb), xi=r/R, e>=xi^2, t>=weighted objective norm.
R=c.R;U=c.U;s=norm(c.C*z);vb=c.K*z./U;vn=(nom-c.u0)./U;
% Explicit analytic witness within the same invariant set, independent of
% solver success. Numerical guards in this research prototype are not WCET.
r=s;v=vb;[witnessOK,res,endUB]=motion_gate24(c,z,d,v,r);u=c.u0+U.*v;accepted=false;flag=0;ms=0;
if ~witnessOK,return;end
A=[eye(4),-eye(4),zeros(4,3);-eye(4),-eye(4),zeros(4,3); ...
 eye(4),zeros(4),-ones(4,1),zeros(4,2);-eye(4),zeros(4),-ones(4,1),zeros(4,2); ...
 zeros(5,4),c.Gu.*U',-(c.k-.1*(c.k-c.linear))*R,c.gain*R^2,zeros(5,1); ...
 zeros(1,8),(c.dispGain+c.shapeGain)*R,0,0];
b=[vb;-vb;zeros(8,1);-c.linear*s;d];sc=max(1e-12,max(max(abs(A),[],2),abs(b)));A=A./sc;b=b./sc;
F=[c.C*c.Bd*diag(U)/R,zeros(13,7)];g=-c.C*c.Ad*z/R;
a=zeros(11,1);a(10)=-c.endGain*R;soc(1)=secondordercone(F,g,a,-1);
a(9)=-c.dispGain/c.ell;soc(2)=secondordercone(F,g,a,-d/(c.ell*R));
F2=zeros(2,11);F2(1,9)=2;F2(2,10)=1;a=zeros(11,1);a(10)=1;soc(3)=secondordercone(F2,[0;1],a,-1);
W=diag([.1;1;1;1].*U);W=W/max(diag(W));fs=max(1,norm(W*vn));a=zeros(11,1);a(11)=1;soc(4)=secondordercone([W/fs,zeros(4,7)],W*vn/fs,a,0);
lo=max(-1,([0;-1;-1;-1]-c.u0)./U);hi=min(1,([20;1;1;1]-c.u0)./U);
ticSolver=tic;[y,~,flag]=coneprog([zeros(10,1);1],soc,A,b,[],[],[lo;zeros(4,1);s/R;0;0],[hi;2*ones(4,1);1;1;inf],sopt);ms=1000*toc(ticSolver);
if flag>0&&~isempty(y)&&all(isfinite(y))
 vv=y(1:4);rr=R*y(9);[ok,rrs,e]=motion_gate24(c,z,d,vv,rr);
 % Do not accept a numerically infeasible candidate. Keep the witness.
 if ok,v=vv;r=rr;res=rrs;endUB=e;accepted=true;end
end
u=c.u0+U.*v;
end

function r=dt_motion_barrier24(P,H)
% Safe set C={||Cz||<=R, d(p)>=ell||Cz||}. d is Lipschitz and accounts
% for all three physical shapes, all obstacles and ground. No fixed p*.
% Invariance is proven with a pointwise witness and analytic remainder.
to=tic;c=motion_certificate24(P,H);offline=1000*toc(to);o=opts();G=CBF_COMMON_GEOMETRY(P);sopt=optimoptions('coneprog','Display','none');
parts=[obs([4;0;2],.4),obs([0;-4;3],.4)];rows=cell(0,30);bad=false;nc=0;deviation=0;
for k=1:5
 % Include exact hover (to test departure freedom), interior and near
 % ground/obstacle clearance budget. Position never reset during a run.
 y=zeros(13,1);y(6+mod(k,3)+1)=1;y(5)=.2;y(10)=.1;
 s=.65*c.R;if k==1,s=0;end;z=(c.C\(y/norm(y)))*s;
 p=[0;0;2];if k==2,p(3)=G.loadSafetyRadius+1.2*c.ell*s;elseif k==3,p(1)=4-.4-G.loadSafetyRadius-1.2*c.ell*s;elseif k==4,p=[-1;.5;1];elseif k==5,p=[2;1;3];end
 x=motion_unchart24(z,p);
 for step=1:12
  tm=tic;z=motion_chart24(x);s=norm(c.C*z);d=min(clearance24(x(8:10),[0;0;-1],P,parts,o,G));b=d-c.ell*s;member=s<=c.R&&b>=0&&x(1)>0&&x(16)<0;
  if ~member,bad=true;break;end
  if mod(step,3)==1,nom=c.u0+c.U.*[.8;-.8;.5;-.4];elseif mod(step,3)==2,nom=[20;-.8;.6;-1];else,nom=[0;1;-1;.5];end
  [u,rr,ac,wi,flag,sms,ub,res]=motion_select24(c,z,d,nom,sopt);ms=1000*toc(tm);bad=bad||~wi;
  if ~wi,break;end
  nc=nc+1;deviation=max(deviation,norm(u-c.u0));
  % Independent ODE check of block first-exit bounds, all physical gaps and
  % endpoint membership; not used by the online selector/certificate.
  [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,11),x,odeset('RelTol',1e-12,'AbsTol',1e-14));
  phys=inf(9,1);ex=-inf;
  for j=1:size(X,1)
   xj=X(j,:)';zj=motion_chart24(xj);for a=1:5,ex=max(ex,norm(zj(c.ix{a}))-c.k(a)*rr);end
   [~,m]=CBF_COMMON_MODEL(xj,u,P);cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);BQ=m.b3(3)-cosd(o.bodyDeg)-o.bodyRatePenalty*norm(xj(5:6))^2;
   EE=-xj(16)-cosd(o.cableDeg)-cl*norm(m.pTdot)^2;ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(m.pTdot)^2-u(1)*dot(xj(14:16),m.b3))-o.tensionMin;
   phys=min(phys,[clearance24(xj(8:10),xj(14:16),P,parts,o,G);BQ;EE;ten]);
  end
  xn=X(end,:)';sn=norm(c.C*motion_chart24(xn));dn=min(clearance24(xn(8:10),[0;0;-1],P,parts,o,G));bn=dn-c.ell*sn;post=sn<=c.R+1e-9&&bn>=-1e-9;reserve=min([u-[0;-1;-1;-1];[20;1;1;1]-u]);
  bad=bad||~post||min(phys)<-1e-8||ex>1e-8||sn>ub+1e-8||reserve<0;
  rows(end+1,:)=[{H,k,step,s/c.R,b,rr/c.R,wi,ac,flag,ub/c.R,sn/c.R,bn,post,min(res),ms,sms,ms>=1000*H,ms>200*H,abs(u(1)-c.u0(1)),norm(u(2:4)),ex},num2cell(phys')]; %#ok<AGROW>
  x=xn;
 end
end
r=struct('passed',~bad&&nc==60,'scope','Nonpredictive discrete motion-clearance barrier: exact reduced 13-state dynamics, no fixed position reference, analytic first-exit block and endpoint remainder bounds, physical input/angle/tension and all sphere/capsule/ground constraints. State-dependent tube radius jointly optimized via one SOCP, analytic ZOH feedback is a feasible witness everywhere in certified set. Exact model, static obstacles, fixed H, real arithmetic; local velocity/attitude set remains tiny. No directed rounding or WCET. ODE diagnostics do not prove invariance.','offlineMs',offline,'certificate',c,'maxAppliedDeviation',deviation,'cases',cell2table(rows,'VariableNames',{'Dt','Case','Step','InitialRatio','InitialBarrier','TubeRadiusRatio','Witness','SOCAccepted','SOCFlag','EndpointUpperRatio','ODEEndpointRatio','NextBarrier','PostMembership','MinCertificateReserve','OnlineMs','SOCms','DeadlineMiss','TwentyPercentMiss','ThrustDelta','TorqueNorm','ODEBlockExcess','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}));
end

function n=plane_normal25(z,P,G,a,body,o,n0)
% Candidate separating normals over the whole geometric direction space:
% center normal, ellipsoid metric normal, and principal axes. No claim of
% globally optimal normal. Each candidate is a rigorous support plane for
% the specified static ellipsoid, in real arithmetic.
if ~strcmp(char(a.kind),'ellipsoid'),n=n0;return;end
ax=a.params.axes(:);R=a.R;c=a.center(:);Q=R*diag(1./ax.^2)*R';
pL=z(8:10);q=z(14:16);pQ=pL-P.cableL*q;L=P.cableL;v=pL-pQ;
if body==1,pt=pQ;elseif body==3,pt=pL;else,t=min(1,max(0,-v'*Q*(pQ-c)/(v'*Q*v)));pt=pQ+t*v;end
n1=Q*(pt-c);N=[n0,n1,R,-R];best=-inf;n=n0;mode=1;if isfield(o,'geometryMode'),mode=o.geometryMode;end
for j=1:size(N,2)
 if norm(N(:,j))<1e-12,continue;end
 nn=N(:,j)/norm(N(:,j));rho=norm(ax.*(R'*nn));
 if body==1,g=nn'*(pQ-c)-G.droneSafetyRadius;elseif body==2,g=min(nn'*(pQ-c),nn'*(pL-c))-G.cableSafetyRadius;else,g=nn'*(pL-c)-G.loadSafetyRadius;end
 if mode==2&&body==3,s=.1;rl=G.loadSafetyRadius+s;rs=sqrt(G.loadSafetyRadius*rl);g=nn'*(pL-s*q-c)-sqrt(rs^2+(rl^2-rs^2)*(nn'*q)^2);end
 if mode==3,dd=directional_offset(nn,P,G,o.cableDeg);g=nn'*(pL-P.m*L/(P.m+P.mL)*q-c)+dd(body);end
 g=g-rho;if g>best,best=g;n=nn;end
end
end

function a=ell25(c,ax,ang)
% Static obstacle with specified yaw and pitch (degrees).
z=ang(1);y=ang(2);Rz=[cosd(z),-sind(z),0;sind(z),cosd(z),0;0,0,1];Ry=[cosd(y),0,sind(y);0,1,0;-sind(y),0,cosd(y)];
a=struct('kind','ellipsoid','center',c(:),'R',Rz*Ry,'params',struct('axes',ax(:)));
end

function sc=traj_cases25()
% Paired obstacle orientation cases: identical path, center, axes, state.
% Initial deviations below are physical chart perturbations, not model edits.
sc={...
 'straight_clear',1,obs([.2;1.6;2],.35),[0;0;0;0;0],2;...
 'straight_sphere_close',1,obs([.25;1.05;2],.40),[0;0;0;0;0],2;...
 'ellipsoid_yaw0',1,ell25([.25;1.12;2],[.25;.55;.38],[0;0]),[0;0;0;0;0],2;...
 'ellipsoid_yaw45',1,ell25([.25;1.12;2],[.25;.55;.38],[45;0]),[0;0;0;0;0],2;...
 'ellipsoid_yaw90',1,ell25([.25;1.12;2],[.25;.55;.38],[90;0]),[0;0;0;0;0],2;...
 'curve_two_obstacles',2,[ell25([.15;1.25;2],[.28;.6;.45],[45;25]),ell25([.7;-.9;3.5],[.4;.55;.22],[-35;35])],[8;-5;0;12;.12],2;...
 'descending_ground',3,ell25([1.45;0;1.6],[.3;.55;.35],[20;45]),[0;0;0;0;0],2;...
 'climb_overhead',4,ell25([0;0;5.65],[.5;.35;.3],[0;55]),[0;0;0;0;0],2;...
 'brake_to_stop',5,obs([1.05;0;2],.35),[0;0;0;0;0],2;...
 'diagonal_swing',6,[ell25([.7;1.35;2.1],[.25;.6;.35],[60;-30]),ell25([-1.1;1.1;3.5],[.55;.3;.35],[-30;20])],[15;-10;0;25;.25],2;...
 'hover_tilt_swing',7,obs([2;0;3],.4),[30;8;10;45;.35],1};
end

function D=traj_derivatives25(t,id,d)
% Analytic load output derivatives through order 6. No differentiation of
% numerical waypoints. Each test runs only over the defined time interval.
D=zeros(3,7);switch id
 case 1,D(:,1)=[-1+.65*t;0;2];D(:,2)=[.65;0;0];
 case 2
  D(:,1)=[-1+.55*t;0;2];D(:,2)=[.55;0;0];
  for j=0:6,D(2,j+1)=.35*(pi/d)^j*sin(pi*t/d+j*pi/2);end
 case 3
  D(:,1)=[0;0;1.15];for j=0:6,D(3,j+1)=D(3,j+1)+.48*(pi/d)^j*cos(pi*t/d+j*pi/2);end
 case 4
  D(:,1)=[0;0;2.35];for j=0:6,D(3,j+1)=D(3,j+1)-.5*(pi/d)^j*cos(pi*t/d+j*pi/2);end
 case 5
  v=.9;w=pi/d;D(:,1)=[-.95+v*t/2;0;2];D(:,2)=[v/2;0;0];
  for j=0:6,D(1,j+1)=D(1,j+1)+v/(2*w)*w^j*sin(w*t+j*pi/2);end
 case 6
  D(:,1)=[-.9+.55*t;-.45+.3*t;2];D(:,2)=[.55;.3;0];
  for j=0:6,D(3,j+1)=D(3,j+1)+.18*(pi/d)^j*sin(pi*t/d+j*pi/2);end
 case 7,D(:,1)=[0;0;2];
 case 8
  D(:,1)=[0;0;1.0];for j=0:6,D(3,j+1)=D(3,j+1)+.55*(pi/d)^j*cos(pi*t/d+j*pi/2);end
 otherwise,error('CBFMethod:Trajectory25');
end
end

function [x,u,ref]=traj_flat25(t,id,d,P)
% Same exact flat reconstruction as the existing flat_reconstruct, but
% for the analytic trajectory family above. Heading fixed at zero.
D=traj_derivatives25(t,id,d);acc=D(:,3:7)./factorial(0:4);acc(:,1)=acc(:,1)+[0;0;P.gravity];
[qq,eta]=normal_series(-acc,5);M=P.m+P.mL;F=M*acc(:,1:3)-P.m*P.cableL*qq(:,3:5).*[2 6 12];
[b3,T]=normal_series(F,3);hd=[[1;0;0],zeros(3,2)];[b2,~]=normal_series(cross_series(b3,hd,3),3);b1=cross_series(b2,b3,3);
R=[b1(:,1),b2(:,1),b3(:,1)];Rd=[b1(:,2),b2(:,2),b3(:,2)];Rdd=2*[b1(:,3),b2(:,3),b3(:,3)];W=R'*Rd;Wd=Rd'*Rd+R'*Rdd;
om=[W(3,2);W(1,3);W(2,1)];omd=[Wd(3,2);Wd(1,3);Wd(2,1)];tau=P.J.*omd+cross(om,P.J.*om);
a=.5*sqrt(1+trace(R));assert(a>0.1);Q=[a;(R(3,2)-R(2,3))/(4*a);(R(1,3)-R(3,1))/(4*a);(R(2,1)-R(1,2))/(4*a)];q=qq(:,1);wc=cross(q,qq(:,2));
x=[Q;om;D(:,1);D(:,2);q;wc];u=[T(1);tau];ref=struct('Td',T(2),'Tdd',2*T(3),'eta',eta(1));
end

function x=traj_initial25(x,a)
% Apply attitude and cable perturbations to the reference state. Unit
% quaternions and cable tangency are enforced exactly as model coordinates.
if any(a(1:3))
 th=norm(a(1:3))*pi/180;v=a(1:3)/norm(a(1:3));Q=[cos(th/2);sin(th/2)*v];p=x(1:4);x(1:4)=[Q(1)*p(1)-Q(2:4)'*p(2:4);Q(1)*p(2:4)+p(1)*Q(2:4)+cross(Q(2:4),p(2:4))];
end
if a(4)~=0,R=[cosd(a(4)),0,-sind(a(4));0,1,0;sind(a(4)),0,cosd(a(4))];x(14:16)=R*x(14:16);x(17:19)=R*x(17:19);end
x(17:19)=x(17:19)+[0;a(5);0];x=traj_normalize25(x);
end
function x=traj_normalize25(x)
x(1:4)=x(1:4)/norm(x(1:4));if x(1)<0,x(1:4)=-x(1:4);end
x(14:16)=x(14:16)/norm(x(14:16));x(17:19)=x(17:19)-x(14:16)*(x(14:16)'*x(17:19));
end

function r=plane_pose25(P,H)
% Same states/poses, different normal proposal. Only geometric support
% sufficiency, not global exact distance or next-plane HOCBF validity.
sc=traj_cases25();G=CBF_COMMON_GEOMETRY(P);rows=cell(0,11);bad=false;maxerr=0;
for k=1:size(sc,1)
 d=sc{k,5};parts=sc{k,3};for t=[0,d/4,d/2,3*d/4,d]
  [x,u]=traj_flat25(t,sc{k,2},d,P);x=traj_initial25(x,sc{k,4});
  for mode=1:3
   o=opts();o.geometryMode=mode;pl=makeplanes(x,P,G,parts,o);o.planeMode='METRIC';pn=makeplanes(x,P,G,parts,o);
   a=gaps(x,zeros(6,1),u,P,G,pl,o);b=gaps(x,zeros(6,1),u,P,G,pn,o);
   bad=bad||any(b<a-1e-9);e=0;
   for j=1:numel(pn)-3
    p=pn(j);ob=parts(ceil(j/3));if strcmp(ob.kind,'sphere'),ax=repmat(ob.params.radius,3,1);else,ax=ob.params.axes(:);end
    v=ax.*(ob.R'*p.n);supportPoint=ob.center+ob.R*(ax.*(v/norm(v)));e=max(e,abs(p.n'*(supportPoint-ob.center)-p.support));
   end
   maxerr=max(maxerr,e);rows(end+1,:)={sc{k,1},t,mode,min(a(1:end-6)),min(b(1:end-6)),min(b-a),sum(b(1:end-6)>a(1:end-6)+1e-9),min(a),min(b),e,H}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&maxerr<1e-10,'scope','Rotated static ellipsoid support planes: center normal, ellipsoid metric direction and principal axes, choose greatest valid projected gap for each body. The original radial normal remains a candidate. Same reference states and obstacle poses; no global closest-point or recursive plane renewal proof.','cases',cell2table(rows,'VariableNames',{'Case','Time','Geometry1True2Shift3COM','RadialObsMin','MetricObsMin','MinRowImprovement','ImprovedObstacleRows','RadialAllMin','MetricAllMin','SupportIdentityError','Dt'}));
end

function [w,info]=sd_select25(x,T,Td,un,P,H,parts,o,mode,qopt)
% Same one-hold integrated comparison proof as REV024. Carried thrust/rate.
% Timing includes plane generation, row construction, QP and final gate.
tm=tic;G=CBF_COMMON_GEOMETRY(P);pl=makeplanes(x,P,G,parts,o);K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);rad=zeros(6,1);w=[];
[b,s0,ini,lam]=stage_pack24(x,rad,[T T],[Td Td],zeros(3,1),P,pl,o,mode);
info=struct('reason','INITIAL_STAGE','ms',NaN,'initial',min(ini),'lower',NaN,'count',0,'planes',pl,'terminal',NaN,'qpms',0,'certms',0,'affineError',0);
if ~K.ok,info.reason='THRUST_KERNEL';elseif min(ini)>=o.margin
 info.reason='NO_CERTIFIED_CANDIDATE';lo=[K.nu(1);-1;-1];hi=[K.nu(2);1;1];S=[100;.42725;.57001];A=zeros(numel(b),3);
 for j=1:3,ej=zeros(3,1);ej(j)=S(j);A(:,j)=(stage_pack24(x,rad,[T T],[Td Td],ej,P,pl,o,mode)-b)/S(j);end
 nom=[2*(min(20,max(0,un(1)))-T-H*Td)/H^2;un(2:3)];nom=min(hi,max(lo,nom));pad=zeros(size(b));threshold=lam.*(o.margin-exp(-lam*H).*s0)./(-expm1(-lam*H));
 for j=1:3
  if toc(tm)>=H,info.reason='DEADLINE';break;end
  tq=tic;[v,flag]=point_qp20(A,b-threshold-pad,lo,hi,nom,S,qopt);info.qpms=info.qpms+1000*toc(tq);if isempty(v),info.reason=sprintf('QP_%d',flag);break;end
  tc=tic;[L,valid]=hold_lower24(x,T,Td,H,v,P,pl,o,mode);chain=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],v(1));info.certms=info.certms+1000*toc(tc);info.count=j;if ~valid||~chain,break;end
  actual=stage_pack24(x,rad,[T T],[Td Td],v,P,pl,o,mode);info.affineError=max(info.affineError,max(abs(actual-(A*v+b))./(1+abs(actual))));
  terminal=exp(-lam*H).*s0+(-expm1(-lam*H)).*L./lam;info.lower=min([s0;terminal]);info.terminal=min(terminal);
  if all(L>=threshold)&&all(terminal>=o.margin-1e-12),w=v;info.reason='CERTIFIED';break;end
  pad=max(pad,max(0,actual-L)+1e-9);
 end
end
info.ms=1000*toc(tm);
end

function r=trajectory_joint25(P,H)
% Closed-loop research nominal controller: analytic flat feedforward +
% fixed hover-LQR state-error feedback. NOT the installed HLC, and no
% trajectory correction. Same nominal reference and feedback for methods.
% Baseline ZOH and baseline D2T isolate input-profile effects. A filter
% stops on rejection/deadline; no arbitrary unsafe fallback is applied.
sc=traj_cases25();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));kernel_path24();qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
modes={'BASE_ZOH','BASE_D2T','DT_TRUE_RADIAL','DT_TRUE_METRIC','SHIFT_CT_METRIC','COM_CT_METRIC'};
rows=cell(0,51);summary=cell(0,15);bad=false;optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,ur,ref]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:numel(modes)
  mode=modes{j};x=x0;T=ur(1);Td=ref.Td;done=0;certs=0;deadline=0;interventions=0;maxerr=0;physMin=inf;tt=zeros(0,1);last='COMPLETE';ct=contains(mode,'_CT_');base=startsWith(mode,'BASE');d2t=ct||strcmp(mode,'BASE_D2T');
  o=opts();o.margin=1e-7;o.substeps=max(4,ceil(H/(.025/12)));if contains(mode,'METRIC'),o.planeMode='METRIC';end
  if startsWith(mode,'SHIFT'),o.geometryMode=2;elseif startsWith(mode,'COM'),o.geometryMode=3;else,o.geometryMode=1;end
  for step=1:N
   t=(step-1)*H;Tdstart=Td;if ~d2t,Tdstart=NaN;end;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nomMs=1000*toc(tm);uncl=min([20;1;1;1],max([0;-1;-1;-1],un));
   online=tic;pl=makeplanes(x,P,G,parts,o);reason='BASELINE';cert=false;w=[];nev=0;lower=NaN;ini=NaN;renew=NaN;cbfMs=0;qpms=0;certms=0;ta=NaN;te=NaN;qend=NaN;u=nan(4,1);
   if strcmp(mode,'BASE_ZOH'),u=uncl;
   elseif strcmp(mode,'BASE_D2T')
    kr=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);if kr.ok,w=[min(kr.nu(2),max(kr.nu(1),2*(uncl(1)-T-H*Td)/H^2));uncl(2:3)];else,reason='THRUST_KERNEL';end
   elseif ct
    if startsWith(mode,'SHIFT'),cm='SHIFT_CT';else,cm='COM_CT';end
    [w,inf25]=sd_select25(x,T,Td,un,P,H,parts,o,cm,qopt);pl=inf25.planes;cert=~isempty(w);reason=inf25.reason;nev=inf25.count;ini=inf25.initial;lower=inf25.lower;qpms=inf25.qpms;certms=inf25.certms;bad=bad||inf25.affineError>1e-7;
   else
    [uu,bb,~,nev]=dt_candidate15(x,un,P,H,parts,o,false);cert=~isempty(uu);reason='NO_CERTIFIED_CANDIDATE';if cert,u=uu;pl=bb.planes;lower=min(bb.intervalLower);ini=min(bb.initial);reason='CERTIFIED';end
   end
   cbfMs=1000*toc(online);total=nomMs+cbfMs;tt(end+1,1)=total;onTime=total<1000*H;deadline=deadline+~onTime;certs=certs+cert;
   if d2t&&~isempty(w),te=T+H*Td+.5*H^2*w(1);qend=Td+H*w(1);u=[T;w(2:3);0];ta=w(1);elseif ~d2t&&all(isfinite(u)),te=u(1);end
   apply=all(isfinite(u))&&(base||cert)&&onTime;if ~onTime,reason='DEADLINE';end
   gmin=nan(1,9);ang=[NaN NaN];input=NaN;targetPos=xr(8:10);err=norm(x(8:10)-xr(8:10));corr=NaN;nextK=false;phys=NaN;
   if apply
    if d2t,uf=@(s)[T+Td*s+.5*w(1)*s*s;w(2:3);0];[Tr,~]=thrust_ranges24(T,Td,w(1),H);input=min([Tr(1);20-Tr(2);1-abs(w(2:3))]);corr=norm(([te;w(2:3);0]-uncl)./[20;1;1;1]);else,uf=@(~)u;input=min([u-[0;-1;-1;-1];[20;1;1;1]-u]);corr=norm((u-uncl)./[20;1;1;1]);end
    [ts,X]=ode45(@(s,y)CBF_COMMON_MODEL(y,uf(s),P),linspace(0,H,9),x,optODE);gmin=inf(1,9);ang=[0 0];op=o;op.geometryMode=1;
    for l=1:size(X,1)
     xx=X(l,:)';ui=uf(ts(l));[~,a]=CBF_COMMON_MODEL(xx,ui,P);gg=gaps(xx,zeros(6,1),ui,P,G,pl,op);gmin=min(gmin,group_min16(gg,pl));ang=max(ang,[acosd(min(1,max(-1,a.b3(3)))),acosd(min(1,max(-1,-xx(16))))]);
     if cert&&~ct,gg2=gaps(xx,zeros(6,1),ui,P,G,pl,o);bad=bad||any(gg2<bb.intervalLower-1e-7);end
    end
    phys=min(gmin);physMin=min(physMin,phys);xn=traj_normalize25(X(end,:)');[xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);targetPos=xrn(8:10);err=norm(xn(8:10)-targetPos);maxerr=max(maxerr,err);interventions=interventions+(corr>1e-6);done=done+1;
    if d2t,kr=CBF_REAL_D2T_INPUT_KERNEL(te,qend,H,[0;20]);nextK=kr.ok;if ct,[~,~,st]=stage_pack24(xn,zeros(6,1),[te te],[qend qend],zeros(3,1),P,makeplanes(xn,P,G,parts,o),o,cm);renew=min(st);end;end
    if cert,bad=bad||phys< -1e-6||input< -1e-8||(d2t&&~nextK);end
    x=xn;if d2t,T=te;Td=qend;end
    if phys< -1e-6||input< -1e-8,reason='SAMPLED_PLANE_OR_INPUT_VIOLATION';end
   end
   rows(end+1,:)=[{sc{k,1},mode,H,step,t,reason,cert,onTime,apply,nev,ini,lower,renew,nomMs,cbfMs,total,qpms,certms,corr,err,un(1),u(1),te,ta,qend,nextK,input,ang(1),ang(2)},num2cell(gmin),num2cell([un(2:4);u(2:4);x(8:10);targetPos;Tdstart]')]; %#ok<AGROW>
   if ~apply||strcmp(reason,'SAMPLED_PLANE_OR_INPUT_VIOLATION'),last=reason;break;end
  end
  if isempty(tt),m=NaN;mx=NaN;p95=NaN;else,v=sort(tt);m=median(v);mx=max(v);p95=v(max(1,ceil(.95*numel(v))));end
  if ~isfinite(physMin),physMin=NaN;end
  summary(end+1,:)={sc{k,1},mode,H,N,done,certs,deadline,interventions,done==N&&strcmp(last,'COMPLETE'),last,m,p95,mx,maxerr,physMin}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Full nonlinear closed-loop research trajectory stress test, analytic flat reference + fixed hover LQR nominal; not actual HLC or trajectory correction. Six fixed modes, no method switching, stop on rejection or measured deadline; baseline not certified. CT integrated one-hold proof; DT one-hold proof; no recursive guarantee. All part/ground/angle/tension/input constraints; static rotated ellipsoids via exact support planes (negative plane gap is not collision proof). Current angle-energy prototype, not production cable Bernstein.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','CertificateLower','RenewInitial','NominalMs','CBFMs','NominalPlusCBFMs','QPms','CertMs','ScaledCorrection','TrackingError','RawThrust','CandidateStartThrust','CandidateEndThrust','ThrustAcceleration','EndThrustRate','NextKernel','InputReserve','BodyTiltMaxDeg','CableTiltMaxDeg','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','NomTauX','NomTauY','NomTauZ','CandidateTauX','CandidateTauY','CandidateTauZ','LoadX','LoadY','LoadZ','RefX','RefY','RefZ','StartThrustRate'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','PlannedSteps','AppliedSteps','CertifiedSteps','DeadlineMisses','Interventions','Completed','StopReason','MedianMs','P95Ms','MaxMs','MaxTrackingError','MinSampledPhysicalGap'}));
end

function r=traj_method_screen25(P,H)
% Additional families are NOT ready for closed-loop certification. Compare
% their pointwise joint feasibility and separately physical interval gates
% on the exact same trajectory/pose samples. D2T snapshot sets Td=0 solely
% for compatibility with old point-row prototypes; not a carried profile.
sc=traj_cases25();G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;o.substeps=max(4,ceil(H/(.025/12)));kernel_path24();modes={'SHIFT_CT','COM_CT','BACKSTEP_CT','ROM_ACT_CT','RECT_CT','IC_BASE_CT','IC_GAIN2_CT','IC_GAIN4_CT','MOTION_SET_MEMBERSHIP'};rows=cell(0,21);bad=false;c=motion_certificate24(P,H);
for k=1:size(sc,1)
 parts=sc{k,3};d=sc{k,5};for t=[0,d/2,d]
  [x,un,ref]=traj_flat25(t,sc{k,2},d,P);x=traj_initial25(x,sc{k,4});
  for j=1:numel(modes)
   mode=modes{j};oo=o;raw=startsWith(mode,'IC_');tm=tic;w=[];flag=0;rho=NaN;initial=NaN;err=0;tb=false;member=false;groups=nan(1,9);
   if j==9
    z=motion_chart24(x);s=norm(c.C*z);dist=min(clearance24(x(8:10),[0;0;-1],P,parts,o,G));initial=min(c.R-s,dist-c.ell*s);member=initial>=0&&x(1)>0&&x(16)<0;ms=1000*toc(tm);
   else
    if raw
     fac=2^(j-6);[A,b,l,err]=ic_joint(x,P,parts,[.02 .04],fac*[2 4 8 16]);lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=un;S=[20;1;1;1];
    else
     T=un(1);kr=CBF_REAL_D2T_INPUT_KERNEL(T,0,H,[0;20]);if ~kr.ok,rows(end+1,:)=[{sc{k,1},t,mode,H,ref.Td,NaN,NaN,0,false,false,false,1000*toc(tm)},num2cell(groups)];continue;end %#ok<AGROW>
     lo=[kr.nu(1);-1;-1];hi=[kr.nu(2);1;1];nom=[ref.Tdd;un(2:3)];S=[100;.42725;.57001];
     if j==1,oo.geometryMode=2;else,oo.geometryMode=3;end
     [A,b,l,err]=ct_cached20(x,T,P,H,parts,oo,mode,nom,lo,hi);
    end
    [w,flag,rho]=joint_qp16(A,b,lo,hi,nom,S);initial=min(l);member=initial>=0;ms=1000*toc(tm);bad=bad||~isfinite(err)||err>1e-6;
    if ~isempty(w)
     if raw,bb=research_tube(x,w,P,H,parts,oo,zeros(6,1),false);valid=bb.tubeValid;else,bb=poly_tube(x,T,0,w,P,H,parts,oo);valid=bb.valid;end
     if valid,groups=group_min16(bb.intervalLower,bb.planes);end;tb=bb.passed;member=initial>=0;
    end
   end
   rows(end+1,:)=[{sc{k,1},t,mode,H,ref.Td,initial,rho,flag,~isempty(w),tb,member,ms},num2cell(groups)]; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Pointwise diagnostic across identical trajectory/obstacle pose samples for all eight existing CT prototypes and motion-set membership. D2T Td=0 snapshot convention explicitly recorded, not carried closed loop. LP/QP and separate physical tube checks, not higher-stage or recursive certificate. ICCBF and all other prototype point rows use original radial planes. Motion-set test is membership only.','cases',cell2table(rows,'VariableNames',{'Case','Time','Method','Dt','ReferenceThrustRate','InitialMin','JointPointMargin','QPFlag','Candidate','PhysicalTube','InitialMembership','PointSearchMs','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension'}));
end

function c=body_design26(P,H,o)
% Body angular momentum l=J.*omega. For diagonal positive J,
% ||omega cross l|| <= gamma*||l||^2, gamma=(max(1/J)-min(1/J))/2
% by the variance identity and Popoviciu's inequality.
% Witness tau=-k*l0 held for H; all bounds depend on configured H.
c.J=P.J(:);c.jmin=min(c.J);c.H=H;c.R=.04;c.k=min(1/H,.9/c.R);c.gamma=(max(1./c.J)-min(1./c.J))/2;
a=c.k*H;c.D=H*(1+a/2)/c.jmin;c.rho=1-a+c.gamma*c.R*H*(1+a+a^2/3);
c.theta=o.bodyDeg*pi/180;c.penalty=o.bodyRatePenalty;
C=cos(c.theta)+c.penalty*((1+a)*c.R/c.jmin)^2;
assert(c.rho<1&&C<1,'CBFMethod:BodyDesign26','Period/radius requires redesign');
% acos derivative bounded on [cos(theta),C]; covers the physical energy BQ.
beta=c.penalty*(1+a)^2*c.R/c.jmin^2/sqrt(1-C*C);
c.ell=max(c.D/(1-c.rho),c.D+beta)*1.000001;
end
function [initial,res,detail]=body_guard26(x,u,c)
% Arbitrary ZOH tau. From norm(l(s))<=r+s*||tau|| and Duhamel,
% ||l(H)||<=||l0+H*tau||+gamma*(H*r^2+H^2*r*a+H^3*a^2/3).
% Angle drift <= integral norm(omega), including the full 3-axis gyro.
l=c.J.*x(5:7);r=norm(l);Q=x(1:4);theta=acos(max(-1,min(1,Q(1)^2-Q(2)^2-Q(3)^2+Q(4)^2)));
a=norm(u(2:4));H=c.H;delta=(H*r+.5*H^2*a)/c.jmin;
re=norm(l+H*u(2:4))+c.gamma*(H*r*r+H*H*r*a+H^3*a*a/3);
initial=[c.R-r;c.theta-theta-c.ell*r];
energy=cos(min(pi,theta+delta))-cos(c.theta)-c.penalty*((r+H*a)/c.jmin)^2;
res=[c.R-re;c.theta-theta-delta-c.ell*re;energy];
detail=[theta,r,delta,re,energy];
end
function r=body_guard_test26(P,H)
o=opts();c=body_design26(P,H,o);bad=false;rows=cell(0,13);mg=(P.m+P.mL)*P.gravity;
% Boundary and near-boundary states with varied yaw, tilt axis and momentum.
for i=1:64
 v=randn(3,1);v=v/norm(v);l=c.R*(.05+.94*mod(i,16)/15)*v;
 th=(c.theta-c.ell*norm(l))*(.5+.4999*mod(i,4)/3);az=2*pi*rand;
 x=hover(P);x(1:4)=[cos(th/2);sin(th/2)*cos(az);sin(th/2)*sin(az);0];x(5:7)=l./c.J;
 u=[mg;-c.k*l];[ini,b,d]=body_guard26(x,u,c);
 [~,X]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,H,31),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
 thetaMax=0;energy=inf;ratio=0;
 for j=1:size(X,1)
  y=X(j,:)';[~,a]=CBF_COMMON_MODEL(y,u,P);thetaMax=max(thetaMax,acos(max(-1,min(1,a.b3(3)))));energy=min(energy,a.b3(3)-cos(c.theta)-c.penalty*norm(y(5:6))^2);ratio=max(ratio,norm(c.J.*y(5:7))/(norm(l)+H*norm(u(2:4))));
 end
 xn=X(end,:)';[post,~,~]=body_guard26(xn,u,c);rn=norm(c.J.*xn(5:7));reserve=min([ini;b]);ok=reserve>=-1e-12&&all(post>=-1e-9)&&rn<=d(4)+1e-9&&thetaMax<=d(1)+d(3)+1e-9&&energy>=d(5)-1e-9&&max(abs(u(2:4)))<=1&&ratio<=1+1e-9;
 bad=bad||~ok;rows(end+1,:)={i,H,c.R,c.rho,c.ell,min(ini),min(b),rn/norm(l),d(4)/norm(l),thetaMax*180/pi,energy,min(post),ok}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Analytic nonpredictive BODY-only invariant set for exact rigid-body ZOH torque; proof witness tau=-k*l0. Includes existing BQ energy bound, all 3 torque axes. Full coupled plant ODE used as independent check, NOT a joint cable/obstacle invariant proof. R=.04 Nms fixed research design, H-dependent coefficients.','certificate',c,'cases',cell2table(rows,'VariableNames',{'Case','Dt','MomentumRadius','ContractionUpper','AngularReserveCoeff','InitialReserve','CertificateReserve','ODEEndRatio','CertifiedEndRatio','MaxTiltDeg','MinBodyEnergy','NextMembership','Check'}));
end
function b=guard_tube26(x,u,P,H,parts,o,c)
b=research_tube(x,u,P,H,parts,o,zeros(6,1),false);[ini,g,d]=body_guard26(x,u,c);
b.guardInitial=min(ini);b.guardTerminal=min(g);b.guardEndMomentum=d(4);b.residual=[b.residual;ini;g];b.passed=b.passed&&all(ini>=0)&&all(g>=0);
end
function [u,b,nev]=guard_candidate26(x,u0,P,H,parts,o,c,qopt)
% All accepted inputs pass same physical tube and body invariant gate.
% Full physical box in QP; finite proposal search is NOT exhaustive.
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);W=diag([4 1 1 1]);nom=u0./S;z=min(hi,max(lo,nom));
f=@(zz)guard_tube26(x,S.*zz,P,H,parts,o,c);b=f(z);nev=1;u=[];
if b.passed,u=S.*z;return;end
if b.guardInitial<0,return;end
J=zeros(numel(b.residual),4);
for j=1:4
 y=z;h=1e-4;if y(j)+h>hi(j),h=-h;end;y(j)=y(j)+h;d=f(y);nev=nev+1;J(:,j)=(d.residual-b.residual)/h;
end
sca=max(1e-5,max(abs([J,b.residual]),[],2));AA=J./sca;cc=(b.residual-J*z)./sca;
[y,~,flag]=quadprog(blkdiag(2*W,2e3),[-2*W*nom;1e3],[-AA,-ones(size(AA,1),1)],cc,[],[],[lo;0],[hi;Inf],[],qopt);
if flag>0&&~isempty(y)&&all(isfinite(y)),d=f(min(hi,max(lo,y(1:4))));nev=nev+1;if d.passed,u=S.*min(hi,max(lo,y(1:4)));b=d;return;end;end
l=c.J.*x(5:7);mg=(P.m+P.mL)*P.gravity;td=-c.k*l;seeds=[[S(1)*z(1);td],[mg;td],[mg;0;0;0]]./S;best=inf;
for j=1:size(seeds,2)
 zz=min(hi,max(lo,seeds(:,j)));d=f(zz);nev=nev+1;cost=(zz-nom)'*W*(zz-nom);if d.passed&&cost<best,u=S.*zz;b=d;best=cost;end
end
end
function [u,b,ini,flag,nev]=ic_candidate26(x,un,P,H,parts,o,qopt)
% ICCBF fixed gain 4x point rows, initial lower stages, physical tube only.
% This DOES NOT certify intersample ICCBF Lie stages or recursive feasibility.
[A,d,l]=ic_joint(x,P,parts,[.02 .04],4*[2 4 8 16]);ini=min(l);u=[];b=[];flag=-9;nev=0;if ini<o.margin,return;end
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=min(hi,max(lo,un));sc=max(1,abs(d)+abs(A)*max(abs(lo),abs(hi)));
if all(A*nom+d>=0),v=nom;flag=1;else,[z,~,flag]=quadprog(2*eye(4),-2*nom./S,-(A.*S')./sc,d./sc,[],[],lo./S,hi./S,[],qopt);v=[];if flag>0&&~isempty(z)&&all(isfinite(z)),v=min(hi,max(lo,S.*z));end;end
if isempty(v)||any((A*v+d)./sc< -1e-9),return;end
b=research_tube(x,v,P,H,parts,o,zeros(6,1),false);nev=1;if b.passed,u=v;end
end
function sc=active_cases26()
% Reference intentionally crosses a protective volume; not a claim that
% an alternative route exists from every initial condition. Same nominal
% path for all modes. Different static orientation; genuine active tests.
s=traj_cases25();sc={...
 'active_side_sphere',1,obs([.65;.55;2],.4),zeros(5,1),3;...
 'active_ell_yaw0',1,ell25([.65;.78;2],[.25;.55;.38],[0;0]),zeros(5,1),3;...
 'active_ell_yaw45',1,ell25([.65;.78;2],[.25;.55;.38],[45;0]),zeros(5,1),3;...
 'active_ell_yaw90',1,ell25([.65;.78;2],[.25;.55;.38],[90;0]),zeros(5,1),3;...
 'active_ground',8,obs([4;0;2],.4),zeros(5,1),3;...
 'active_overhead',4,ell25([0;0;5.35],[.5;.35;.3],[0;55]),zeros(5,1),3;...
 'active_curve',2,[ell25([.65;.85;2],[.28;.6;.45],[45;25]),ell25([.7;-1.1;3.5],[.4;.55;.22],[-35;35])],zeros(5,1),3;...
 'hover_tilt_swing',7,s{11,3},s{11,4},2;...
 'diagonal_swing',6,s{10,3},s{10,4},2};
end

function r=trajectory_active26(P,H)
% Closed-loop research nominal controller: analytic flat feedforward +
% fixed hover-LQR state-error feedback. NOT the installed HLC, and no
% trajectory correction. Same nominal reference and feedback for methods.
% Baseline ZOH and baseline D2T isolate input-profile effects. A filter
% stops on rejection/deadline; no arbitrary unsafe fallback is applied.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));kernel_path24();qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
modes={'BASE_ZOH','DT_TRUE_METRIC','DT_BODY_GUARD_METRIC','IC_GAIN4_POINT_TUBE','SHIFT_CT_METRIC','COM_CT_METRIC'};c26=body_design26(P,H,opts());
rows=cell(0,54);summary=cell(0,15);bad=false;optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,ur,ref]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:numel(modes)
  mode=modes{j};x=x0;T=ur(1);Td=ref.Td;done=0;certs=0;deadline=0;interventions=0;maxerr=0;physMin=inf;tt=zeros(0,1);last='COMPLETE';ct=contains(mode,'_CT_');base=startsWith(mode,'BASE');d2t=ct||strcmp(mode,'BASE_D2T');
  o=opts();o.margin=1e-7;o.substeps=max(4,ceil(H/(.025/12)));if contains(mode,'METRIC'),o.planeMode='METRIC';end
  if startsWith(mode,'SHIFT'),o.geometryMode=2;elseif startsWith(mode,'COM'),o.geometryMode=3;else,o.geometryMode=1;end
  for step=1:N
   t=(step-1)*H;Tdstart=Td;if ~d2t,Tdstart=NaN;end;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nomMs=1000*toc(tm);uncl=min([20;1;1;1],max([0;-1;-1;-1],un));
   online=tic;pl=makeplanes(x,P,G,parts,o);reason='BASELINE';cert=false;w=[];nev=0;lower=NaN;ini=NaN;renew=NaN;cbfMs=0;qpms=0;certms=0;ta=NaN;te=NaN;qend=NaN;u=nan(4,1);guardIni=NaN;guardPost=NaN;guardMom=NaN;
   if strcmp(mode,'BASE_ZOH'),u=uncl;
   elseif strcmp(mode,'BASE_D2T')
    kr=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);if kr.ok,w=[min(kr.nu(2),max(kr.nu(1),2*(uncl(1)-T-H*Td)/H^2));uncl(2:3)];else,reason='THRUST_KERNEL';end
   elseif ct
    if startsWith(mode,'SHIFT'),cm='SHIFT_CT';else,cm='COM_CT';end
    [w,inf25]=sd_select25(x,T,Td,un,P,H,parts,o,cm,qopt);pl=inf25.planes;cert=~isempty(w);reason=inf25.reason;nev=inf25.count;ini=inf25.initial;lower=inf25.lower;qpms=inf25.qpms;certms=inf25.certms;bad=bad||inf25.affineError>1e-7;
   elseif strcmp(mode,'DT_BODY_GUARD_METRIC')
    [uu,bb,nev]=guard_candidate26(x,un,P,H,parts,o,c26,qopt);guardIni=bb.guardInitial;guardPost=bb.guardTerminal;guardMom=bb.guardEndMomentum;cert=~isempty(uu);reason='NO_CERTIFIED_GUARD';if guardIni<0,reason='BODY_GUARD_INITIAL';end;if cert,u=uu;pl=bb.planes;lower=min(bb.intervalLower);ini=min(bb.initial);reason='CERTIFIED';end
   elseif strcmp(mode,'IC_GAIN4_POINT_TUBE')
    [uu,bb,ini,flag,nev]=ic_candidate26(x,un,P,H,parts,o,qopt);cert=~isempty(uu);reason=sprintf('IC_POINT_OR_TUBE_%d',flag);if cert,u=uu;pl=bb.planes;lower=min(bb.intervalLower);reason='CERTIFIED';end
   else
    [uu,bb,~,nev]=dt_candidate15(x,un,P,H,parts,o,false);cert=~isempty(uu);reason='NO_CERTIFIED_CANDIDATE';if cert,u=uu;pl=bb.planes;lower=min(bb.intervalLower);ini=min(bb.initial);reason='CERTIFIED';end
   end
   cbfMs=1000*toc(online);total=nomMs+cbfMs;tt(end+1,1)=total;onTime=total<1000*H;deadline=deadline+~onTime;certs=certs+cert;
   if d2t&&~isempty(w),te=T+H*Td+.5*H^2*w(1);qend=Td+H*w(1);u=[T;w(2:3);0];ta=w(1);elseif ~d2t&&all(isfinite(u)),te=u(1);end
   apply=all(isfinite(u))&&(base||cert)&&onTime;if ~onTime,reason='DEADLINE';end
   gmin=nan(1,9);ang=[NaN NaN];input=NaN;targetPos=xr(8:10);err=norm(x(8:10)-xr(8:10));corr=NaN;nextK=false;phys=NaN;
   if apply
    if d2t,uf=@(s)[T+Td*s+.5*w(1)*s*s;w(2:3);0];[Tr,~]=thrust_ranges24(T,Td,w(1),H);input=min([Tr(1);20-Tr(2);1-abs(w(2:3))]);corr=norm(([te;w(2:3);0]-uncl)./[20;1;1;1]);else,uf=@(~)u;input=min([u-[0;-1;-1;-1];[20;1;1;1]-u]);corr=norm((u-uncl)./[20;1;1;1]);end
    [ts,X]=ode45(@(s,y)CBF_COMMON_MODEL(y,uf(s),P),linspace(0,H,9),x,optODE);gmin=inf(1,9);ang=[0 0];op=o;op.geometryMode=1;
    for l=1:size(X,1)
     xx=X(l,:)';ui=uf(ts(l));[~,a]=CBF_COMMON_MODEL(xx,ui,P);gg=gaps(xx,zeros(6,1),ui,P,G,pl,op);gmin=min(gmin,group_min16(gg,pl));ang=max(ang,[acosd(min(1,max(-1,a.b3(3)))),acosd(min(1,max(-1,-xx(16))))]);
     if cert&&~ct,gg2=gaps(xx,zeros(6,1),ui,P,G,pl,o);bad=bad||any(gg2<bb.intervalLower-1e-7);end
    end
    phys=min(gmin);physMin=min(physMin,phys);xn=traj_normalize25(X(end,:)');[xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);targetPos=xrn(8:10);err=norm(xn(8:10)-targetPos);maxerr=max(maxerr,err);interventions=interventions+(corr>1e-6);done=done+1;
    if d2t,kr=CBF_REAL_D2T_INPUT_KERNEL(te,qend,H,[0;20]);nextK=kr.ok;if ct,[~,~,st]=stage_pack24(xn,zeros(6,1),[te te],[qend qend],zeros(3,1),P,makeplanes(xn,P,G,parts,o),o,cm);renew=min(st);end;end
    if cert,bad=bad||phys< -1e-6||input< -1e-8||(d2t&&~nextK);if strcmp(mode,'DT_BODY_GUARD_METRIC'),[gin,~,~]=body_guard26(xn,u,c26);bad=bad||min(gin)<-1e-7;end;end
    x=xn;if d2t,T=te;Td=qend;end
    if phys< -1e-6||input< -1e-8,reason='SAMPLED_PLANE_OR_INPUT_VIOLATION';end
   end
   rows(end+1,:)=[{sc{k,1},mode,H,step,t,reason,cert,onTime,apply,nev,ini,lower,renew,nomMs,cbfMs,total,qpms,certms,corr,err,un(1),u(1),te,ta,qend,nextK,input,ang(1),ang(2)},num2cell(gmin),num2cell([un(2:4);u(2:4);x(8:10);targetPos;Tdstart;guardIni;guardPost;guardMom]')]; %#ok<AGROW>
   if ~apply||strcmp(reason,'SAMPLED_PLANE_OR_INPUT_VIOLATION'),last=reason;break;end
  end
  if isempty(tt),m=NaN;mx=NaN;p95=NaN;else,v=sort(tt);m=median(v);mx=max(v);p95=v(max(1,ceil(.95*numel(v))));end
  if ~isfinite(physMin),physMin=NaN;end
  summary(end+1,:)={sc{k,1},mode,H,N,done,certs,deadline,interventions,done==N&&strcmp(last,'COMPLETE'),last,m,p95,mx,maxerr,physMin}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Active reference trajectories intentionally intersect protection volumes; common flat reference + fixed hover LQR, not HLC/trajectory correction. Six fixed modes; DT_BODY_GUARD adds analytic body-only invariant gate, joint physical tube; ICCBF point rows plus initial membership and physical tube only, no full ICCBF proof. All geometry/ground/body/cable/tension/input constraints, static rotated ellipsoids. Stops on candidate rejection or measured deadline; no joint recursive guarantee.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','CertificateLower','RenewInitial','NominalMs','CBFMs','NominalPlusCBFMs','QPms','CertMs','ScaledCorrection','TrackingError','RawThrust','CandidateStartThrust','CandidateEndThrust','ThrustAcceleration','EndThrustRate','NextKernel','InputReserve','BodyTiltMaxDeg','CableTiltMaxDeg','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','NomTauX','NomTauY','NomTauZ','CandidateTauX','CandidateTauY','CandidateTauZ','LoadX','LoadY','LoadZ','RefX','RefY','RefZ','StartThrustRate','BodyGuardInitial','BodyGuardTerminal','BodyGuardMomentumUpper'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','PlannedSteps','AppliedSteps','CertifiedSteps','DeadlineMisses','Interventions','Completed','StopReason','MedianMs','P95Ms','MaxMs','MaxTrackingError','MinSampledPhysicalGap'}));
end



function [y,n,inside]=project_obstacle27(p,a)
% Euclidean projection on a solid ellipsoid. The returned point is made
% feasible even if the finite root solve is slightly inaccurate. Any
% nonzero proposed normal still gives a valid support plane (not a claim
% of exact floating-point distance). No iterative nonlinear optimizer.
R=a.R;c=a.center(:);if strcmp(char(a.kind),'sphere'),ax=repmat(a.params.radius,3,1);else,ax=a.params.axes(:);end
v=R'*(p-c);inside=norm(v./ax)<=1;
if inside,y=p;n=zeros(3,1);return;end
if strcmp(char(a.kind),'sphere'),y=c+ax(1)*(p-c)/norm(p-c);else
 d=ax.^2;lo=0;hi=norm(ax.*v); % root lies in [0,hi]
 for it=1:30
  mid=(lo+hi)/2;if sum((ax.*v./(d+mid)).^2)>1,lo=mid;else,hi=mid;end
 end
 w=d.*v./(d+hi);w=w/max(1,norm(w./ax));y=c+R*w;
end
n=p-y;if norm(n)>1e-12,n=n/norm(n);else,n=zeros(3,1);end
end

function [n,g]=closest_plane27(x,P,G,a,b,n0)
% Maximize the true-shape fixed-plane clearance. For the cable, minimize
% squared distance of a point on the segment to the solid obstacle. This
% is a convex scalar problem with monotone derivative. Endpoint checks
% avoid the nested bisection for many flight configurations.
pL=x(8:10);pQ=pL-P.cableL*x(14:16);v=pL-pQ;
if b==1,pt=pQ;elseif b==3,pt=pL;else
 [y0,~,in0]=project_obstacle27(pQ,a);[y1,~,in1]=project_obstacle27(pL,a);
 if in0||v'*(pQ-y0)>=0,pt=pQ;elseif in1||v'*(pL-y1)<=0,pt=pL;else
  lo=0;hi=1;for it=1:18
   t=(lo+hi)/2;pt=pQ+t*v;[y,~,inside]=project_obstacle27(pt,a);
   if inside,lo=t;hi=t;break;end
   if v'*(pt-y)>0,hi=t;else,lo=t;end
  end
  pt=pQ+(lo+hi)/2*v;
 end
end
[~,nn]=project_obstacle27(pt,a);n=n0;g=plane_gap27(x,P,G,a,b,n0);
if norm(nn)>0,gg=plane_gap27(x,P,G,a,b,nn);if gg>g,n=nn;g=gg;end;end
end

function g=plane_gap27(x,P,G,a,b,n)
if strcmp(char(a.kind),'sphere'),rho=a.params.radius;else,rho=norm(a.params.axes(:).*(a.R'*n));end
pL=x(8:10)-a.center(:);pQ=pL-P.cableL*x(14:16);
if b==1,g=n'*pQ-G.droneSafetyRadius-rho;elseif b==2,g=min(n'*pL,n'*pQ)-G.cableSafetyRadius-rho;else,g=n'*pL-G.loadSafetyRadius-rho;end
end

function r=late_authority27(P,H)
% Exactly upright constant-speed reference states, not reconstructed
% unlogged actual angular states. Analytic all-input displacement bound
% for a single hold; in fact valid for any bounded measurable thrust/torque.
% For yaw-only obstacles, use a feasible witness point in the obstacle
% and separate horizontal and vertical displacement in the distance bound.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);M=P.m+P.mL;mL=P.m*P.cableL;mg=M*P.gravity;Tmax=20;a=Tmax/mL;
dxy=a/(2*M)*(Tmax*H^4/12+mL*a^2*H^6/30);
ang=.5*(a+sqrt(3)/min(P.J))*H^2;
if ang<pi/2,dz=.5*H^2*max(P.gravity,(Tmax+mL*a^2*H^2)/M-P.gravity);else,dz=.5*H^2*(P.gravity+(Tmax+mL*a^2*H^2)/M);end
u=[mg;0;0;0];o=opts();o.margin=1e-7;o.geometryMode=1;o.substeps=max(4,ceil(H/(.025/12)));om=o;om.planeMode='METRIC';oc=o;oc.planeMode='CLOSEST';
probes=[1.325 1.55 2.025 2.025];rows=cell(0,15);bad=false;
for k=1:4
 ob=sc{k,3};d=sc{k,5};tlist=unique([0:H:d-H,probes(k)]);
 for t=tlist
  [x,~]=traj_flat25(t,1,d,P);xn=x;xn(8:10)=x(8:10)+H*x(11:13);
  [y,nn,inside]=project_obstacle27(xn(8:10),ob);delta=xn(8:10)-y;
  upper=hypot(norm(delta(1:2))+dxy,abs(delta(3))+dz)-G.loadSafetyRadius;
  % Endpoint projection plane, valid for the entire constant-velocity
  % trajectory when both endpoint gaps are nonnegative. All parts share
  % the same horizontal coordinates on the upright submanifold. Evaluate
  % all other physical margins explicitly, not just the load.
  if inside||norm(nn)<1e-12,exactLower=-inf;else
   sup0=plane_gap27(x,P,G,ob,3,nn);sup1=plane_gap27(xn,P,G,ob,3,nn);
   exactLower=min(sup0,sup1);
  end
  pm=makeplanes(x,P,G,ob,om);pc=makeplanes(x,P,G,ob,oc);pm0=gaps(x,zeros(6,1),u,P,G,pm,om);pc0=gaps(x,zeros(6,1),u,P,G,pc,oc);
  bad=bad||any(pc0<pm0-1e-9);omf=om;omf.fixedPlanes=pm;ocf=oc;ocf.fixedPlanes=pc;
  bm=research_tube(x,u,P,H,ob,omf,zeros(6,1),false);bc=research_tube(x,u,P,H,ob,ocf,zeros(6,1),false);
  % Exact nominal upright motion has positive energy, tension and ground;
  % for yaw-only obstacles the load's horizontal plane separates all 3
  % parts if its radius is largest and the plane is horizontal.
  phys=min([exactLower;min(gaps(x,zeros(6,1),u,P,G,pc(4:end),o));G.loadSafetyRadius-max(G.droneSafetyRadius,G.cableSafetyRadius)]);
  exactSafe=phys>=0&&abs(nn(3))<1e-9;
  bad=bad||(upper< -1e-9&&(exactSafe||bm.passed||bc.passed));
  rows(end+1,:)={sc{k,1},H,t,abs(t-probes(k))<1e-10,dxy,dz,norm(delta)-G.loadSafetyRadius,upper,upper<0,exactLower,exactSafe,min(pm0(1:3)),min(pc0(1:3)),bm.passed,bc.passed}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Analytic all-input load endpoint impossibility bound and exact upright nominal witness; four straight static obstacle references, not unlogged actual states. Compare original metric normals to closest-point support candidates. Negative upper implies safety-volume violation, not necessarily contact. Positive upper is inconclusive. Fixed H, real arithmetic.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Time','REV026StopTimeProbe','MaxHorizontalDeviation','MaxVerticalDeviation','NominalEndpointWitnessGap','AllInputEndpointGapUpper','AllInputImpossible','NominalFixedPlaneGap','ExactNominalSafe','MetricInitialObsMin','ClosestInitialObsMin','MetricTubePass','ClosestTubePass'}));
end

function c=affine_design27(x,P,G,parts,o,lam)
% Candidate affine stage functions designed from hover linearization.
% Their values and derivatives are subsequently evaluated on the exact
% original nonlinear model. This is NOT the exact nonlinear HOCBF chain.
% Fix all support planes for the entire run, so no hidden renewal of lower
% stages. For a capsule both endpoints must be in the same halfspace.
[A,~]=hover_linear(P);E=zeros(16,19);E(:,[2:4,5:7,8:10,11:13,14:15,17:18])=eye(16);
C=zeros(0,19);off=zeros(0,1);base=[];labels=cell(0,1);pl=makeplanes(x,P,G,parts,o);R=[G.droneSafetyRadius,G.cableSafetyRadius,G.loadSafetyRadius];F=eye(16)+A/lam;
% A common plane can avoid contradictory body-specific geometric steering
% when one plane separates the entire stack. Select from the three actual
% per-part normals by the largest minimum geometric clearance.
for k=1:numel(parts)
 ids=3*(k-1)+(1:3);a=parts(k);best=-inf;nn=pl(ids(1)).n;
 for ix=ids,n=pl(ix).n;gg=min([plane_gap27(x,P,G,a,1,n),plane_gap27(x,P,G,a,2,n),plane_gap27(x,P,G,a,3,n)]);if gg>best,best=gg;nn=n;end;end
 if best>=o.margin
  if strcmp(char(a.kind),'sphere'),rho=a.params.radius;else,rho=norm(a.params.axes(:).*(a.R'*nn));end
  for ix=ids,pl(ix).n=nn;pl(ix).support=rho;end
 end
end
for j=1:numel(pl)
 p=pl(j);n=p.n;if p.body==1,ends=P.cableL;elseif p.body==2,ends=[0 P.cableL];else,ends=0;end
 for s=ends
  lh=zeros(1,16);lh(7:8)=n(1:2)';lh(13:14)=-s*n(1:2)';lv=zeros(1,16);lv(9)=n(3);
  if norm(n(1:2))<1e-10,order=2;elseif s>0,order=4;else,order=6;end
  constant=-n'*p.c-p.support-R(p.body);
  for i=0:order-1
   a=(lh*F^i+lv*F^min(i,1))*E;a(16)=a(16)-s*n(3);
   C(end+1,:)=a;off(end+1,1)=constant;base(end+1,1)=i==0;labels{end+1,1}=sprintf('%s_L%.3g_STAGE%d',p.name,s,i); %#ok<AGROW>
  end
 end
end
c=struct('C',C,'offset',off,'base',logical(base),'labels',{labels},'planes',pl,'lambda',lam,'blockNorm',[vecnorm(C(:,1:4),2,2),vecnorm(C(:,5:7),2,2),vecnorm(C(:,8:10),2,2),vecnorm(C(:,11:13),2,2),vecnorm(C(:,14:16),2,2),vecnorm(C(:,17:19),2,2)]);
end

function [A,b,h]=affine_rows27(x,P,o,c)
% Exact Lie derivative for all affine stages and the two physical energy
% barriers. Exact affine instantaneous tension lower bound. No input
% derivative, approximate plant, or nonlinear solver needed.
[f,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);B=zeros(19,4);B(11:13,1)=x(14:16)*(x(14:16)'*d.b3)/(P.m+P.mL);B(17:19,1)=-cross(x(14:16),d.b3)/(P.m*P.cableL);B(5:7,2:4)=diag(1./P.J);
q=x(14:16);wc=x(17:19);Q=x(1:4);w=x(5:7);cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);
GQ=zeros(1,19);GQ(1:4)=2*(Q.*[1;-1;-1;1])';GQ(5:6)=-2*o.bodyRatePenalty*w(1:2)';
GC=zeros(1,19);GC(14:16)=-[0 0 1]-2*cl*(dot(wc,wc)*q-dot(q,wc)*wc)';GC(17:19)=-2*cl*(dot(q,q)*wc-dot(q,wc)*q)';
h=[c.C*x+c.offset;d.b3(3)-cosd(o.bodyDeg)-o.bodyRatePenalty*dot(w(1:2),w(1:2));-q(3)-cosd(o.cableDeg)-cl*dot(d.pTdot,d.pTdot)];
C=[c.C;GQ;GC];A=C*B;b=C*f+c.lambda*h;
A(end+1,:)=[-P.mL/(P.m+P.mL)*dot(q,d.b3),0,0,0];b(end+1,1)=P.mL/(P.m+P.mL)*P.m*P.cableL*dot(d.pTdot,d.pTdot)-o.tensionMin;
end

function [u,bb,st,flag,init,point,qpms,certms,candidate]=affine_candidate27(x,un,P,H,parts,o,c,qopt)
% One joint QP across full physical input box. Exact point rows are only a
% proposal; acceptance requires the physical AND stage interval certificate.
% No candidate fallback, no horizon, no switch of lambda/plane during run.
[A,b,h]=affine_rows27(x,P,o,c);init=min(h);u=[];bb=[];st='INITIAL_STAGE';flag=-9;point=NaN;qpms=0;certms=0;candidate=[];
if init<o.margin,return;end
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);z0=min(hi,max(lo,un./S));AS=A.*S';scale=max(1,abs(b)+sum(abs(AS),2));reserve=1e-5*scale;tm=tic;
if all(AS*z0+b>=reserve),z=z0;flag=1;else
 W=diag([4 1 1 1]);[z,~,flag]=quadprog(2*W,-2*W*(un./S),-AS./scale,(b-reserve)./scale,[],[],lo,hi,[],qopt);
end
qpms=1000*toc(tm);st='POINT_QP';if flag<=0||isempty(z)||any(~isfinite(z)),return;end
z=min(hi,max(lo,z));v=S.*z;candidate=v;point=min((A*v+b)./scale);if point<0,st='POINT_RESIDUAL';return;end
of=o;of.fixedPlanes=c.planes;of.affineStages=c;tm=tic;bb=research_tube(x,v,P,H,parts,of,zeros(6,1),false);certms=1000*toc(tm);
st='INTERVAL_REJECT';if bb.passed,u=v;st='CERTIFIED';end
end

function r=affine_trajectory27(P,H)
% Compare current closest-plane one-hold filter and two fixed affine-stage
% designs. Common nominal controller and all 9 active environments.
% Freeze plane for affine design, renew only for pure DT. A stopped test is
% not an emergency policy. No joint recursive feasibility asserted.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);modes={'DT_CLOSEST','AFFINE_STAGE_L5','AFFINE_STAGE_L6'};gains=[0 5 6];
rows=cell(0,79);summary=cell(0,17);bad=false;lpopt=optimoptions('linprog','Display','none');
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,~]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:3
  x=x0;o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=max(4,ceil(H/(.025/12)));lam=gains(j);tm=tic;c=[];
  if lam>0,c=affine_design27(x,P,G,parts,o,lam);o.fixedPlanes=c.planes;h0=c.C*x+c.offset;gg=gaps(x,zeros(6,1),[P.gravity*(P.m+P.mL);0;0;0],P,G,c.planes,o);bad=bad||abs(min(h0(c.base))-min(gg(1:numel(c.planes))))>1e-9;end
  setup=1000*toc(tm);tt=zeros(0,1);done=0;inter=0;miss=0;first=NaN;last='COMPLETE';minPhys=inf;maxErr=0;
  for step=1:N
   t=(step-1)*H;xstart=x;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nom=min([20;1;1;1],max([0;-1;-1;-1],un));nomms=1000*toc(tm);
   tm=tic;planems=0;qpms=0;certms=0;ini=NaN;point=NaN;flag=NaN;nev=1;of=o;candidate=[];
   if lam==0
    pt=tic;of.fixedPlanes=makeplanes(x,P,G,parts,o);planems=1000*toc(pt);[u,bb,~,nev]=dt_candidate15(x,un,P,H,parts,of,false);st='NO_CERTIFIED_CANDIDATE';if ~isempty(u),st='CERTIFIED';end
   else
    [u,bb,st,flag,ini,point,qpms,certms,candidate]=affine_candidate27(x,un,P,H,parts,o,c,qopt);
   end
   cbfms=1000*toc(tm);total=nomms+cbfms;tt(end+1,1)=total;onTime=total<1000*H;miss=miss+~onTime;cert=~isempty(u);apply=cert&&onTime;if ~onTime,st='DEADLINE';end
   tube=NaN;stage=NaN;terminal=NaN;if ~isempty(bb)&&isfield(bb,'intervalLower'),tube=min(bb.intervalLower);if isfield(bb,'stageLower'),stage=min(bb.stageLower);terminal=min(bb.stageTerminal);end;end
   corr=NaN;phys=nan(1,9);actualStage=NaN;nextStage=NaN;err=norm(x(8:10)-p);uu=nan(4,1);if cert,uu=u;end
   limitInit='';limitTube='';lpMargin=NaN;lpFlag=NaN;rejectedODEStage=NaN;rejectedODEPhysical=NaN;
   if ~apply&&lam>0
    % OFFLINE diagnosis only. The LP ranges over the full physical input box.
    [AA,dd,hh]=affine_rows27(x,P,o,c);labels=[c.labels;{'BODY_ENERGY';'CABLE_ENERGY'}];[~,ix]=min(hh);limitInit=labels{ix};
    if ~isempty(bb)&&isfield(bb,'stageLower'),[~,ix]=min(bb.stageLower);limitTube=c.labels{ix};end
    SS=[20;1;1;1];AA=AA.*SS';ss=max(1,abs(dd)+sum(abs(AA),2));
    [vv,~,lpFlag]=linprog([zeros(4,1);-1],[-AA./ss,ones(size(AA,1),1)],dd./ss,[],[],[0;-1;-1;-1;-inf],[1;1;1;1;inf],lpopt);if lpFlag>0&&~isempty(vv),lpMargin=vv(5);end
    if ~isempty(candidate)
     [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,candidate,P),linspace(0,H,33),x,optODE);rejectedODEStage=inf;rejectedODEPhysical=inf;
     for ll=1:size(Y,1),yy=Y(ll,:)';rejectedODEStage=min(rejectedODEStage,min(c.C*yy+c.offset));rejectedODEPhysical=min(rejectedODEPhysical,min(gaps(yy,zeros(6,1),candidate,P,G,c.planes,o)));end
    end
   end
   if apply
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,optODE);phys=inf(1,9);actualStage=inf;
    for l=1:size(X,1)
     xx=X(l,:)';gv=gaps(xx,zeros(6,1),u,P,G,bb.planes,of);phys=min(phys,group_min16(gv,bb.planes));bad=bad||any(gv<bb.intervalLower-1e-7);
     if lam>0,hs=c.C*xx+c.offset;actualStage=min(actualStage,min(hs));bad=bad||any(hs<bb.stageLower-1e-7);end
    end
    xn=traj_normalize25(X(end,:)');if dot(xn(1:4),X(end,1:4)')<0,xn(1:4)=-xn(1:4);end; if lam>0,nextStage=min(c.C*xn+c.offset);bad=bad||nextStage< -1e-7||any(c.C*xn+c.offset<bb.stageTerminal-1e-7);else,actualStage=NaN;end
    [xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);err=norm(xn(8:10)-xrn(8:10));maxErr=max(maxErr,err);corr=norm((u-nom)./[20;1;1;1]);if corr>1e-6,inter=inter+1;if isnan(first),first=t;end;end
    minPhys=min(minPhys,min(phys));bad=bad||min(phys)<-1e-7;done=done+1;x=xn;
   end
   candLog=nan(4,1);if ~isempty(candidate),candLog=candidate;elseif cert,candLog=u;end
   rows(end+1,:)=[{sc{k,1},modes{j},H,lam,step,t,st,cert,onTime,apply,nev,ini,point,tube,stage,terminal,actualStage,nextStage,nomms,planems,qpms,certms,cbfms,total,corr,err},num2cell(uu'),num2cell(x(8:10)'),{flag},num2cell(phys),{limitInit,limitTube,lpMargin,lpFlag,rejectedODEStage,rejectedODEPhysical},num2cell(xstart'),num2cell(un'),num2cell(p'),num2cell(candLog')]; %#ok<AGROW>
   if ~apply,last=st;break;end
  end
  v=sort(tt);if ~isfinite(minPhys),minPhys=NaN;end
  summary(end+1,:)={sc{k,1},modes{j},H,lam,N,done,inter,first,miss,done==N&&strcmp(last,'COMPLETE'),last,median(v),v(max(1,ceil(.95*numel(v)))),max(v),setup,minPhys,maxErr}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Nonpredictive one-hold comparison: closest support plane candidates, two fixed-gain affine state-stage prototypes. Stage coefficients designed from hover linearization, but exact nonlinear Lie rows and interval state/physical gates. Fixed planes per stage run; no joint recursive guarantee, no HLC or reference correction. Full input box, one QP for affine-stage modes; measured deadline includes common research nominal controller.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Lambda','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','PointNormalized','PhysicalTubeLower','StageTubeLower','StageTerminalLower','ODEStageMin','NextStage','NominalMs','PlaneMs','QPms','CertMs','CBFMs','TotalMs','ScaledCorrection','TrackingError','Thrust','TauX','TauY','TauZ','LoadX','LoadY','LoadZ','QPFlag','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','LimitingInitialStage','LimitingTubeStage','OfflineJointPointMargin','OfflineLPFlag','RejectedCandidateODEStageMin','RejectedCandidateODEPhysicalMin','StartQ0','StartQ1','StartQ2','StartQ3','StartWx','StartWy','StartWz','StartLoadX','StartLoadY','StartLoadZ','StartVx','StartVy','StartVz','StartCableX','StartCableY','StartCableZ','StartCableWx','StartCableWy','StartCableWz','NominalThrust','NominalTauX','NominalTauY','NominalTauZ','ReferenceX','ReferenceY','ReferenceZ','ProposedThrust','ProposedTauX','ProposedTauY','ProposedTauZ'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','Lambda','PlannedSteps','AppliedSteps','Interventions','FirstInterventionTime','DeadlineMisses','Completed','StopReason','MedianMs','P95Ms','MaxMs','OfflineSetupMs','MinSampledPhysicalGap','MaxTrackingError'}));
end

function [low,high,pl]=vertical_slab27(x,P,G,parts,o)
% For an exactly upright vertical stack on a fixed horizontal line, choose
% a fixed horizontal separating plane where available; otherwise a common
% vertical separating plane for all shapes. This defines a sufficient
% vertical free slab, not the entire 3-D safe space. Static obstacles.
low=o.groundZ+max([G.loadSafetyRadius,G.cableSafetyRadius,G.droneSafetyRadius-P.cableL]);high=inf;pl=makeplanes(x,P,G,parts,o);
for k=1:numel(parts)
 a=parts(k);R=a.R;if strcmp(char(a.kind),'sphere'),ax=repmat(a.params.radius,3,1);else,ax=a.params.axes(:);end
 d=x(8:10)-a.center;d(3)=0;radmax=max([G.droneSafetyRadius,G.loadSafetyRadius,G.cableSafetyRadius]);h=-inf;
 if norm(d)>1e-12,n=d/norm(d);h=n'*d-norm(ax.*(R'*n))-radmax;end
 if h<o.margin
  zsup=norm(ax.*(R'*[0;0;1]));below=a.center(3)-zsup-max([G.loadSafetyRadius,P.cableL+G.droneSafetyRadius,P.cableL+G.cableSafetyRadius]);above=a.center(3)+zsup+max([G.loadSafetyRadius,G.cableSafetyRadius,G.droneSafetyRadius-P.cableL]);
  if x(10)<=below,n=[0;0;-1];high=min(high,below);elseif x(10)>=above,n=[0;0;1];low=max(low,above);else,error('CBFMethod:VerticalSlab','No chosen fixed vertical/horizontal separating slab for initial state');end
 end
 for b=1:3,j=3*(k-1)+b;pl(j).n=n;pl(j).support=norm(ax.*(R'*n));end
end
low=low+o.margin;high=high-o.margin;assert(low<high);
end

function [lowGap,highGap]=vertical_accel_res27(z,v,a,low,high,ap,am,H)
% Lower condition increases with a; upper condition decreases with a.
% Min/max of z+v*s+.5*a*s^2 on [0,H] are exact.
zn=z+v*H+.5*a*H^2;vn=v+a*H;tt=[0 H];if a~=0&&-v/a>0&&-v/a<H,tt(end+1)=-v/a;end
zz=z+v*tt+.5*a*tt.^2;bb=vertical_barrier16(zn,vn,low,high,ap,am,H);
lowGap=min(min(zz)-low,bb(1));highGap=min(high-max(zz),bb(2));
end

function [u,interval,res]=vertical_filter27(z,v,un,low,high,ap,am,H,P)
% Exact nonpredictive one-step acceleration interval. The clipped braking
% witness is feasible everywhere in the certified stopping-distance set.
% Bisection returns the feasible side of each monotone constraint. No
% input-grid truncation and no priority assigned among axes (this is an
% invariant-submanifold benchmark, not a 3-D method).
u=[];interval=[NaN NaN];res=[NaN NaN];if min(vertical_barrier16(z,v,low,high,ap,am,H))< -1e-11,return;end
aw=min(ap,max(-am,-v/H));[w1,w2]=vertical_accel_res27(z,v,aw,low,high,ap,am,H);if min([w1 w2])< -1e-11,return;end
[fl,~]=vertical_accel_res27(z,v,-am,low,high,ap,am,H);[~,fu]=vertical_accel_res27(z,v,ap,low,high,ap,am,H);
al=-am;au=ap;
if fl<0
 l=-am;r=aw;for j=1:40,m=(l+r)/2;[f,~]=vertical_accel_res27(z,v,m,low,high,ap,am,H);if f>=0,r=m;else,l=m;end;end;al=r;
end
if fu<0
 l=aw;r=ap;for j=1:40,m=(l+r)/2;[~,f]=vertical_accel_res27(z,v,m,low,high,ap,am,H);if f>=0,l=m;else,r=m;end;end;au=l;
end
if al>au+1e-12,return;end
an=un(1)/(P.m+P.mL)-P.gravity;a=min(au,max(al,an));[r1,r2]=vertical_accel_res27(z,v,a,low,high,ap,am,H);if min([r1 r2])< -1e-11,return;end
u=[(P.m+P.mL)*(P.gravity+a);0;0;0];interval=[al au];res=[r1 r2];
end

function r=vertical_active27(P,H)
% Active vertical references from REV026, exact upright manifold.
% Analytic exact propagation (not numerical resets). Independent full
% original nonlinear ODE check. Proved recursively feasible for the fixed
% slab and fixed sampling period in real arithmetic, exact model.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-6;o.geometryMode=1;M=P.m+P.mL;Tlo=o.tensionMin*M/P.mL+1e-6;ap=20/M-P.gravity;am=P.gravity-Tlo/M;
[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));optODE=odeset('RelTol',1e-11,'AbsTol',1e-13);
rows=cell(0,28);summary=cell(0,12);bad=false;
for k=[5 6]
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[x,~]=traj_flat25(0,sc{k,2},dur,P);assert(norm(x([2:7,11:12,14:15,17:19]))<1e-12&&abs(x(16)+1)<1e-12);
 [low,high,pl]=vertical_slab27(x,P,G,parts,o);done=0;inter=0;tt=zeros(0,1);minb=inf;maxODE=0;minPhys=inf;last='COMPLETE';deadline=0;
 for step=1:N
  t=(step-1)*H;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nomms=1000*toc(tm);tm=tic;
  z=x(10);v=x(13);b0=vertical_barrier16(z,v,low,high,ap,am,H);[u,interval,res]=vertical_filter27(z,v,un,low,high,ap,am,H,P);filterms=1000*toc(tm);total=nomms+filterms;tt(end+1,1)=total;
  cert=~isempty(u);onTime=total<1000*H;deadline=deadline+~onTime;apply=cert&&onTime;st='CERTIFIED';if ~cert,st='INVARIANT_OR_INPUT_REJECT';elseif ~onTime,st='DEADLINE';end
  if ~cert,bad=true;end
  ulog=NaN;xn=x;bn=[NaN;NaN];gp=nan(1,9);ex=NaN;err=NaN;
  if apply
   ulog=u(1);a=u(1)/M-P.gravity;xn(10)=z+H*v+.5*a*H^2;xn(13)=v+H*a;bn=vertical_barrier16(xn(10),xn(13),low,high,ap,am,H);ts=[0 H];if a~=0&&-v/a>0&&-v/a<H,ts(end+1)=-v/a;end
   gp=inf(1,9);for s=ts,y=x;y(10)=z+v*s+.5*a*s^2;y(13)=v+a*s;gp=min(gp,group_min16(gaps(y,zeros(6,1),u,P,G,pl,o),pl));end
   [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 H],x,optODE);ex=norm(X(end,:)'-xn,inf);[xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);err=norm(xn(8:10)-xrn(8:10));
   minb=min(minb,min(bn));minPhys=min(minPhys,min(gp));maxODE=max(maxODE,ex);bad=bad||min(bn)< -1e-10||min(gp)<0||u(1)<Tlo-1e-10||u(1)>20+1e-10||ex>1e-8;done=done+1;inter=inter+(abs(u(1)-min(20,max(Tlo,un(1))))>1e-6);x=xn;
  end
  rows(end+1,:)=[{sc{k,1},H,step,t,st,cert,onTime,apply,nomms,filterms,total,z,v,min(b0),interval(1),interval(2),un(1),ulog,min(res),xn(10),xn(13),min(bn),ex,err},num2cell(gp(1:3)),{min(gp(4:9))}]; %#ok<AGROW>
  if ~apply,last=st;break;end
 end
 if ~isfinite(minb),minb=NaN;end;if ~isfinite(minPhys),minPhys=NaN;end
 summary(end+1,:)={sc{k,1},H,N,done,inter,deadline,done==N&&strcmp(last,'COMPLETE'),last,median(tt),max(tt),minb,minPhys}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact invariant upright/no-swing vertical submanifold only. A fixed safe slab from all protected parts and static obstacles; positive tension and physical thrust limits; sampled stopping distance and exact continuous extrema give a monotone acceleration interval. Braking witness proves recursive feasibility; nominal thrust projected into interval. Not a full 3-D CBF, not an axis-priority method, no HLC. Exact model/fixed H/real arithmetic, no WCET claim.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Step','Time','Status','Certified','OnTime','Applied','NominalMs','FilterMs','TotalMs','InitialZ','InitialVz','InitialBarrier','AccelLower','AccelUpper','NominalThrust','Thrust','IntervalReserve','EndZ','EndVz','EndBarrier','ODEError','TrackingError','ObsBody','ObsCable','ObsLoad','OtherPhysicalMin'}),'planCases',cell2table(summary,'VariableNames',{'Case','Dt','PlannedSteps','AppliedSteps','Interventions','DeadlineMisses','Completed','StopReason','MedianMs','MaxMs','MinInvariantReserve','MinPhysicalGap'}));
end


function v=qmul28(a,b)
v=[a(1)*b(1)-dot(a(2:4),b(2:4));a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end

function [f2,D2]=second28(z,u,P,r,f,d,D)
% Exact x'' and component-block difference bound for x'' on a unit-state
% first-exit ball. Constant raw ZOH input. No finite differences, no jet.
% D bounds f(y)-f(z) block norms. r bounds y-z block norms.
Q=z(1:4);w=z(5:7);q=z(14:16);c=z(17:19);J=P.J(:);T=u(1);M=P.m+P.mL;L=P.m*P.cableL;
Qd=f(1:4);wd=f(5:7);qd=f(14:16);cd=f(17:19);b=d.b3;
bd=2*[Qd(2)*Q(4)+Q(2)*Qd(4)+Qd(1)*Q(3)+Q(1)*Qd(3);Qd(3)*Q(4)+Q(3)*Qd(4)-Qd(1)*Q(2)-Q(1)*Qd(2);Q(1)*Qd(1)-Q(2)*Qd(2)-Q(3)*Qd(3)+Q(4)*Qd(4)];
Qdd=.5*(qmul28(Qd,[0;w])+qmul28(Q,[0;wd]));wdd=-(cross(wd,J.*w)+cross(w,J.*wd))./J;
qdd=cross(cd,q)+cross(c,qd);cdd=-T/L*(cross(qd,b)+cross(q,bd));
S=T*dot(q,b)-L*dot(qd,qd);Sd=T*(dot(qd,b)+dot(q,bd))-2*L*dot(qd,qdd);
f2=[Qdd;wdd;f(11:13);(Sd*q+S*qd)/M;qdd;cdd];
db=2*r(1);dbd=r(2)+2*norm(w)*r(1);dw=norm(w)+r(2);dc=norm(c)+r(6);
dqdd=D(6)+norm(cd)*r(5)+dc*D(5)+r(6)*norm(qd);
dS=T*(r(5)+db)+L*(2*norm(qd)+D(5))*D(5);
dSd=T*(D(5)+norm(qd)*db+dbd+norm(bd)*r(5))+2*L*(D(5)*(norm(qdd)+dqdd)+norm(qd)*dqdd);
D2=[.5*(D(1)*dw+norm(Qd)*r(2)+D(2)+norm(wd)*r(1)); ...
 2*max(J)/min(J)*(D(2)*dw+norm(wd)*r(2)); D(4); ...
 (dSd+abs(Sd)*r(5)+(abs(S)+dS)*D(5)+dS*norm(qd))/M; dqdd; ...
 T/L*(D(5)+norm(qd)*db+dbd+norm(bd)*r(5))];
end

function g=geom_stage28(v,c)
% The ordered base rows equal the fixed-plane geometry gaps for mode 1.
a=v(c.base);g=zeros(numel(c.planes),1);ix=1;
for j=1:numel(c.planes)
 n=1+(c.planes(j).body==2);g(j)=min(a(ix:ix+n-1));ix=ix+n;
end
assert(ix==numel(a)+1);
end

function b=directional_tube28(x,u,P,H,parts,o,c)
% Second-order Taylor with rigorous (real-arithmetic) block remainder.
% Integrate signed affine stage lower polynomials, not norm of travel.
% Fixed plane, all physical constraints, arbitrary finite held input.
b=struct('passed',false,'tubeValid',false,'stageLower',-inf(size(c.offset)),'stageTerminal',-inf(size(c.offset)),'intervalLower',-inf(numel(c.planes)+3,1),'terminalLower',-inf(numel(c.planes)+3,1),'planes',c.planes,'endCenter',x,'endRadius',inf(6,1));
if any(~isfinite(u))||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]),return;end
assert(abs(norm(x(1:4))-1)<1e-10&&abs(norm(x(14:16))-1)<1e-10&&o.geometryMode==1);
G=CBF_COMMON_GEOMETRY(P);pl=c.planes;N=o.substeps;h=H/N;z=x;z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=blocknorm(z-x);
stStart=c.C*z+c.offset-c.blockNorm*r0;stMin=stStart;g0=gaps(z,r0,u,P,G,pl,o);minTube=g0;
for k=1:N
 [f,d]=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 for it=1:18
  D=variation(z,u,P,r);need=r0+h*(v+D)+1e-12;if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4,return;end
 D=variation(z,u,P,r);if any(r<r0+h*(v+D)+1e-12),return;end
 D0=variation(z,u,P,r0);[f2,D2]=second28(z,u,P,r,f,d,D);
 dl=c.C*f-c.blockNorm*D0;al=c.C*f2-c.blockNorm*D2;
 % min_{0<=s<=h} dl*s+.5*al*s^2; interior minimum only for al>0.
 qh=h*dl+.5*h^2*al;mn=min(0,qh);idx=al>0&dl<0&dl+h*al>0;mn(idx)=min(mn(idx),-.5*dl(idx).^2./al(idx));
 direct=c.C*z+c.offset-c.blockNorm*r;linear=stStart+min(0,h*(c.C*f-c.blockNorm*D));
 local=max(direct,max(linear,stStart+mn));stMin=min(stMin,local);stEnd=stStart+qh;
 gp=gaps(z,r,u,P,G,pl,o);ng=numel(pl);gp(1:ng)=max(gp(1:ng),geom_stage28(local,c));minTube=min(minTube,gp);
 % x(h) = x(0)+h*f(x(0))+.5*h^2*x''(xi), componentwise.
 r0=r0+h*D0+.5*h^2*D2;zn=z+h*f+.5*h^2*f2;
 if any(~isfinite(zn))||any(~isfinite(r0))||min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,return;end
 zz=zn;zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));r0=r0+blocknorm(zn-zz);z=zn;
 stStart=max(stEnd,c.C*z+c.offset-c.blockNorm*r0);
end
gEnd=gaps(z,r0,u,P,G,pl,o);gEnd(1:numel(pl))=max(gEnd(1:numel(pl)),geom_stage28(stStart,c));
b=struct('passed',all([g0;minTube;gEnd;stMin;stStart]>=o.margin),'tubeValid',true,'stageLower',stMin,'stageTerminal',stStart,'intervalLower',minTube,'terminalLower',gEnd,'planes',pl,'endCenter',z,'endRadius',r0);
end

function W=accel_metric28(x,P)
% Kinetic mass metric on changes of actual translational and angular
% accelerations, exact at current state. All directions treated equally.
[~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);q=x(14:16);M=P.m+P.mL;b=d.b3;
aL=q*(q'*b)/M;aQ=aL+(b-q*(q'*b))/P.m;
W=diag([P.m*dot(aQ,aQ)+P.mL*dot(aL,aL);1./P.J(:)]);S=[20;1;1;1];W=diag(S)*W*diag(S);W=W/mean(diag(W));
end

function [u,bb,st,flag,init,point,qpms,certms,candidate]=affine_candidate28(x,un,P,H,parts,o,c,qopt,kind)
% Exactly one QP, identical safety rows and full input box for both metrics.
[A,b,h]=affine_rows27(x,P,o,c);init=min(h);u=[];bb=[];st='INITIAL_STAGE';flag=-9;point=NaN;qpms=0;certms=0;candidate=[];
if init<o.margin,return;end
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);z0=min(hi,max(lo,un./S));AS=A.*S';scale=max(1,abs(b)+sum(abs(AS),2));reserve=1e-5*scale;tm=tic;
if kind==1,W=diag([4 1 1 1]);else,W=accel_metric28(x,P);end
% Box projection of the nominal is valid for these positive diagonal costs.
if all(AS*z0+b>=reserve),z=z0;flag=1;else,[z,~,flag]=quadprog(2*W,-2*W*(un./S),-AS./scale,(b-reserve)./scale,[],[],lo,hi,[],qopt);end
qpms=1000*toc(tm);st='POINT_QP';if flag<=0||isempty(z)||any(~isfinite(z)),return;end
z=min(hi,max(lo,z));v=S.*z;candidate=v;point=min((A*v+b)./scale);if point<0,st='POINT_RESIDUAL';return;end
tm=tic;bb=directional_tube28(x,v,P,H,parts,o,c);certms=1000*toc(tm);st='INTERVAL_REJECT';if bb.passed,u=v;st='CERTIFIED';end
end

function r=affine_replay28(P)
% Recorded REV027 candidates (rejected/first/peak), not regenerated states.
H=.025;D=[ ...
1 5 0.17499999999999999 0.99998457063719204 0.0027389375431276998 -0.0048328777701768999 1.0697189636069399e-06 0.14609711811624701 -0.26660440332171198 0.0001355219549515 -0.88625004396469598 -2.58692537650931e-08 2.0000531178624001 0.64999641520432205 -2.1006404375435702e-06 0.0033092773632670998 2.47052125118376e-05 1.43858419848497e-05 -0.99999999959135 0.00078497217709220005 -0.001361633297111 -1.9533700268541799e-10 8.8349556086036092 -0.12005048917026501 0.25257672502513101 -8.8942151356413896e-05 9.1360775083773103 0.020965204523106799 -0.064515997654671003 -8.8942151344584302e-05 1; ...
1 6 1.125 0.99999327848953701 -0.0013253066949865 0.0034184845152466 2.2394874209666201e-05 0.064143133593430005 -0.126182904044841 -1.0323851131437999e-05 -0.32576641776306797 -0.0288296661159427 2.7954309331658602 0.40228424342784502 -0.12333670397972001 1.8401691139465799 0.050931688297719303 0.024744525763183301 -0.99839554865388802 -0.014091754044036099 0.0255248853166547 -8.6254032617448501e-05 -1.9789529787414899 -0.41038836589288002 0.91848898795788503 -3.0033673153540202e-05 11.3465511538871 0.0056399028113205 -0.0170064380140518 -3.00336731535733e-05 1; ...
2 5 2.0499999999999998 0.99981940920648404 0.0079714902238102008 -0.017251212043795601 7.9285162635325904e-07 -0.029735082983735301 0.059901317415094101 4.7866971535481298e-06 0.0155602834766113 -0.15067917159025701 3.16334842018051 0.17408258047323499 -0.224207782370071 1.27698674080248 0.017009480528813799 0.007853204243787 -0.99982448697521198 -0.016322768876171002 0.035600280110860999 1.9347910520956298e-06 -1.24290252842354 -0.66003453816244895 1.54639029703294 -4.3780399580131897e-06 8.8099297941141597 -0.0022082797975642001 0.0073260882251964003 -4.37803995789743e-06 1; ...
2 6 1.425 0.99999699959181099 -0.00074300155856089998 0.0023341610477531 2.1172223288304201e-05 0.066344908725479199 -0.137060579168056 2.94332500005336e-06 -0.135619851558683 -0.030033102338349001 2.8328566698958002 0.38896642185409902 -0.12478221989732501 1.9020974064261 0.0509007521866418 0.0237407854022917 -0.99842149843406103 -0.0168862429264439 0.032840816449834803 -7.9981942412119905e-05 -2.3882720695550699 -0.40554156400991598 0.94478964130869003 -3.6567016346324702e-05 11.4191191798072 0.0047724587762114001 -0.0151897131524846 -3.6567016346245e-05 1; ...
3 5 2.25 0.99984610651851902 0.0116486372743555 -0.013117641842636699 1.37747619710174e-06 -0.034433404885341898 0.035616995340893402 -8.0030022328067797e-07 0.23784595529904001 -0.20462724676160299 2.8574629761736299 0.299908061211692 -0.31587535386077298 0.96614423637966995 0.014116414469723299 0.0124666390055818 -0.999822639148776 -0.026179442792096299 0.029736671439080601 1.1566881701682899e-06 1.3092945625327701 -0.92782070907220704 1.1353448063591101 -1.74098222916247e-06 8.8122087437703893 -0.0038653759891988 0.0063525246389002001 -1.7409822291591901e-06 1; ...
3 6 1.6499999999999999 0.99999505483703399 -0.0018252272054199001 0.0025609183136408998 2.3334890903194002e-05 0.094468120307310902 -0.10099373448631099 -1.20385911597259e-06 0.028179298680108 -0.041242803836980098 2.6544150839887699 0.46123115335751502 -0.17300727970416299 1.4529318722206901 0.039582786284435997 0.035402483639774003 -0.99858893804312499 -0.0205911527804345 0.020294543691416801 -9.6714418883210598e-05 0.188363703835073 -0.581559860311892 0.70750388464395997 -3.7440619762812198e-05 10.864398417233099 0.0073304714206585001 -0.0120683883807143 -3.74406197468646e-05 1; ...
4 5 1.875 0.99984681226578398 0.011837902752201101 -0.0128924806833653 1.4861189617040399e-06 -0.033189523168180503 0.0330506891400483 -1.86091217770057e-06 0.0015133087365505999 -0.204464295903968 2.8330329368543601 0.30889904412784103 -0.31800138456293697 0.94531995012591696 0.0140182512720532 0.0127900395198476 -0.99981993554857396 -0.026887907599588898 0.029548530687420398 1.0056114096164199e-06 1.4968774584942299 -0.93397154221192302 1.10616743690376 -1.23654234075015e-06 8.8109729788970608 -0.0041691892585737 0.0065485827224838001 -1.23654234074344e-06 1; ...
4 6 1.2749999999999999 0.999993573896099 -0.0021771897629989999 0.0028480634685041999 2.33606975118105e-05 0.093170474995156002 -0.096024744241713603 -6.4606033242659796e-06 -0.21332946302123401 -0.040476853902407399 2.6332166114691198 0.46875443001626799 -0.171707789879324 1.4090643249473001 0.038893006856902501 0.035959454140141602 -0.99859614042693601 -0.018850774731626899 0.017675256652841399 -9.7707898040033794e-05 0.45590987084675999 -0.58350565350385797 0.68693882012120799 -3.4100869458888e-05 10.808097551630301 0.0078035325755484997 -0.012365421817622201 -3.4100869446995799e-05 1; ...
7 5 1.675 0.999880144398268 0.0098206854142810999 -0.0119670901294779 -0.0001993236684038 -0.28590221221780299 -0.28372999918202702 -0.0003177347292455 -0.13373788295437 0.28391706437112202 2.4384207275801102 0.41088166867655201 -0.19952239777862599 0.49960022919833902 0.014645129802433699 0.049382930108211799 -0.99867254212128898 -0.039553938513124401 0.027263352890011801 0.00076809129540239996 4.9776692068366604 -0.058537040213915002 0.70391719045575596 0.00053084877712540005 8.6152577413296996 -0.0255108580666151 0.0087955828943973007 0.00053084877712529998 1; ...
7 6 1.7250000000000001 0.99984310933340204 0.017633345572306201 -0.0016795718886611999 -2.96768041447906e-05 0.0490657635477115 -0.066693192102422999 9.1994343638283099e-06 -0.094480446167142601 0.28132770825145498 2.8063130207012499 0.42224842459400103 -0.21328577325119399 1.04743749929049 0.016154072230161898 0.047151057752240197 -0.99875713950050304 -0.042416379177301199 0.035593929340274499 0.00099432997843400001 1.2012845551473501 -0.31952981648930201 0.37372046532808501 4.2682574552413298e-05 8.8026027358065608 -0.075677601870132796 -0.116037706896733 4.26825745478698e-05 1; ...
8 5 1.1000000000000001 0.95023681640546498 -0.0024297869481760001 -0.30360980310066898 0.069750816082435593 0.21650395013181301 1.90036437220173 -0.189138094094009 -1.6559368744449301 -0.375765234494504 2.0682565315917398 -1.02175654082893 -0.50694770850545201 -1.33832694042997 -0.744424567152695 -0.114861123014723 -0.65775298269131299 -0.202784808252432 -0.0084469275454928001 0.23098065792224401 13.9963569739649 -0.086383587746808405 0.90979220048887999 0.0074554304513392003 13.996356973956299 -0.090465170453839394 0.88293892715043198 0.0074554304513241004 1; ...
8 6 0.90000000000000002 0.94155536836702303 -0.042304982062679602 -0.32356361333727401 0.083608402185687894 0.65893921214102702 -0.24819614581033 -0.227900133483284 -1.45104793376049 -0.28791213523957998 2.2191817638673799 -1.32095544136387 -0.57703478705014899 0.236876130566921 -0.67034568678221496 -0.043818462583005501 -0.74075407697112405 -0.311136369741565 1.27093269260744 0.206382403517648 6.9624084818017602 -0.11051360854461199 -1.2139151970147299 0.0096993033896403003 6.96240848180254 -0.22843142865067001 -0.99999999999499001 0.0096993033896401997 1; ...
9 5 1.9750000000000001 0.99887038949066598 0.011198918771017301 0.045905455868471098 0.0050217863985687001 0.0355278987116091 -0.66852544603861397 -0.0149369035166955 -0.26289346044598799 -0.080864489322461403 1.2885380150909 1.1334133968618401 0.15025999892383199 -0.67356291612312702 0.088226606437067298 0.014599008222859099 -0.995993441180969 0.028124279451109901 -0.052651728749631102 0.0017195361361665 13.450657775955101 -0.87295776463152697 0.20659932565568401 0.0013858122403728999 12.193704509811401 -0.024103731043203999 -0.0047950056365887997 0.0013858122402918001 1; ...
9 6 1.75 0.99621442608605604 0.011903158291887201 0.085005712093223496 0.013753581069419299 -0.82052397459608795 -0.183432892603894 -0.035929689228317699 -0.64983581821201497 -0.051194724598282497 0.91230549153529605 1.42121796225148 0.33675512585374601 -1.5286598561528799 -0.036959798252929998 0.0093009814912861002 -0.99927346860426602 0.23054042643952599 -0.52752954583982203 -0.0134370326183749 18.719510842194101 -0.52039312638511503 0.053486046385396599 0.00059196083735670003 13.2539312804512 -0.0118337997362628 -0.073163005774278395 0.00059196083735670003 1; ...
1 5 0.10000000000000001 1 5.7384799452064701e-31 7.9765812816604393e-18 3.0149576469836999e-31 2.96230064811564e-29 4.5123840292443695e-16 1.8695016301970801e-29 -0.93500000000000005 -5.6917509012637395e-36 2 0.65000000000000002 -4.5695608548673201e-34 0 -4.0352297217798102e-20 3.11864662152311e-33 -1 1.6687397880128402e-31 2.2159696862540397e-18 1.7707798492781202e-52 8.8486200000000004 4.5119832135212799e-30 1.66804121106833e-16 1.6733859578944801e-29 8.8486200000037698 0.039699040074184601 -0.089268622347641005 0 2; ...
1 6 0.29999999999999999 1 3.6378424395973094e-30 9.16682073050807e-17 6.1787587173572492e-30 1.4361191014339299e-30 7.7594498594614294e-16 9.1444377971054797e-29 -0.80500000000000105 -1.2757200129648001e-32 2 0.65000000000000002 -2.6598439494978401e-31 0 -7.9045015812058591e-18 4.5407798128030904e-31 -1 5.5836879688711098e-30 1.0945923311478299e-16 5.5667572263493598e-48 8.8486200000000004 1.1307906060187099e-30 3.8237147333674997e-17 1.8622374697451499e-29 8.8486200029072108 0.11853750136534499 -0.266547488769037 0 2; ...
2 5 0.375 1 3.54804295225515e-30 1.20080746490793e-16 1.0089667404668499e-29 -1.3135123566065699e-29 6.5076230324724398e-16 1.14664018993155e-28 -0.75625000000000198 -4.9593097419885706e-32 2 0.65000000000000002 -7.8110291287762505e-31 0 -1.9246872367718902e-17 9.8215134984933999e-31 -1 8.4510619718494492e-30 1.9636044196945699e-16 3.0199161993446302e-47 8.8486200000000004 -7.9775564637529399e-30 -1.43830692944499e-16 9.281105258110209e-30 8.8486200000000999 0.021471317433314499 -0.050234747788579101 0 2; ...
2 6 0.57499999999999996 1 3.1629128130412702e-31 1.4563149558259699e-16 2.3262271151617998e-29 -3.5871682828192997e-29 -4.3284216095386501e-17 1.4564216763445e-28 -0.62625000000000297 -5.2740894140899901e-31 2 0.65000000000000002 -4.7035695810164096e-30 0 -8.5545498575366708e-17 3.1080486506051599e-30 -1 1.109038565596e-29 4.6346682571510803e-16 4.9174487193190403e-46 8.8486200000000004 9.2866721743327713e-31 -6.4052234702565806e-17 4.9766923508364593e-30 8.8486200017087704 0.064109916908594605 -0.14999291572787701 0 2; ...
3 5 0.59999999999999998 1 -1.25619844864567e-31 1.4475518758928499e-16 2.5098985804656199e-29 -3.48340973587981e-29 -9.6925062834610704e-17 1.48232176851662e-28 -0.61000000000000298 -6.5480710578093508e-31 2 0.65000000000000002 -5.4994070182956094e-30 0 -9.7497453113661502e-17 3.3801120578860796e-30 -1 1.06467215622894e-29 4.9235797055111395e-16 6.2619687672261703e-46 8.8486200000000004 1.0114039233633999e-29 8.5935576723079902e-17 1.18191486132538e-29 8.8486200000000892 0.036856403602801201 -0.045035288730578001 0 2; ...
3 6 0.80000000000000004 1 -2.0969157964355497e-30 1.3264028666807101e-16 4.1084591605839802e-29 -5.1087709995670293e-30 -9.5502967454816297e-17 1.68890306865137e-28 -0.48000000000000398 -2.5376493970620699e-30 2 0.65000000000000002 -1.3805216450690499e-29 0 -2.13279706322934e-16 4.8144872056759193e-30 -1 2.6238941324004299e-30 6.3771358268912004e-16 2.5106405147616902e-45 8.8486200000000004 2.5149549035437797e-30 1.9496105461923202e-17 2.9262423773555496e-30 8.8486200017849193 0.110047944472617 -0.134468924498302 0 2; ...
4 5 0.22500000000000001 1 3.0356338554346198e-30 5.8479510402465696e-17 3.1237849909776397e-30 3.0913783156714798e-29 9.6846663813482295e-16 7.0443317394419695e-29 -0.85375000000000101 -1.99618561176278e-33 2 0.65000000000000002 -5.8800562888004299e-32 0 -2.2563030027540399e-18 1.45134437951307e-31 -1 2.7196924557465897e-30 4.5584882432054204e-17 4.7948603638407195e-49 8.8486200000000004 -8.8672859169012087e-30 -5.21380657432492e-17 1.4991761578301999e-29 8.8486200000030504 0.0219065346848548 -0.0259074829104721 0 2; ...
4 6 0.42499999999999999 1 3.0049157806385596e-30 1.3330763117609899e-16 1.3071689768068501e-29 -2.9668576705234998e-29 4.0491802735213502e-16 1.2347123016407899e-28 -0.723750000000002 -1.0250606341993301e-31 2 0.65000000000000002 -1.3733564041258698e-30 0 -3.0713919174058997e-17 1.4458809154832e-30 -1 1.00229112086635e-29 2.63047483329045e-16 7.24924512596917e-47 8.8486200000000004 3.6836567969563394e-30 2.5442002573488697e-18 1.4281084010113199e-29 8.8486200021802102 0.065407791219808595 -0.077353687272059296 0 2; ...
7 5 0.45000000000000001 0.99997408493452999 0.0071992679732164003 -1.4798237050946001e-16 -1.03427665561033e-19 0.029596316178293301 -4.4930311832140897e-16 4.2723159607799503e-19 -0.75249999999999795 0.15889663344051699 1.9999974695604099 0.55000000000000004 0.32657047557143398 -1.4416226632096099e-05 3.9936303680643499e-17 0.017760126917694501 -0.99984227650758395 0.036496548321413497 -3.14966846095961e-16 -4.1369664212629401e-18 8.8481052604314598 -0.00036104603828220001 1.5640002357246901e-16 -1.69894107831066e-19 9.0315169720471893 0.031889525147799497 -0.0379466044610152 0 2; ...
7 6 0.67500000000000004 0.99994695660017796 0.010299708056131601 -1.6067781385390201e-16 3.0342432659843503e-19 0.025272759987684999 4.3205906502037202e-17 -4.4835358290192999e-19 -0.62874999999999603 0.227306533565824 1.9999935455957001 0.55000000000000004 0.27870155728363 -2.0704596404914801e-05 1.4689436723910199e-16 0.025402361134054498 -0.99967730795933096 0.0311357330285408 -6.1701448612267896e-16 -1.11035440249583e-17 8.8502121851458 -0.00051185908353099997 6.3475317033886499e-17 -2.5010145083029603e-19 9.9613405803523101 0.079148201371477697 -0.093729465688040095 0 2; ...
7 5 0.625 0.99977381178278102 0.019037889889116401 -0.0094804905191896004 -6.5737460208131597e-05 0.135829722359256 -0.12583332307990999 0.00032294598782530001 -0.65625398048851102 0.21288500905541699 2.0086314621063899 0.54986113320146102 0.287886643584431 0.12777041919152499 0.0003649869170043 0.024176384060058499 -0.99970764188253103 0.040453184768986399 -0.0080306659870207995 -0.00017944004272150001 8.2942856633241409 -0.193365451834387 0.22821027855279 -0.0001001155548239 9.8509710938238406 -0.029571061025800899 0.035486840207531498 -0.0001001155547896 3; ...
7 6 0.77500000000000002 0.99979718939697204 0.018848552332458 -0.0070927541396015002 -7.0622951840423905e-05 0.23680973163201 -0.224619109810789 0.0003995368779973 -0.57375038423802405 0.253635211910134 2.009195237473 0.54997653002083802 0.246399844061363 0.216491227799888 9.3981809854566797e-05 0.028444756141008901 -0.99959536164164797 0.031505758622683802 -0.0037188115158305001 -0.0001028613401297 7.9330634030944998 -0.22732307349189901 0.25593555841131699 -0.0001413906867259 11.439874012530399 -0.033420856556469397 0.027786708314366099 -0.00014139068668730001 3; ...
2 5 0.625 0.99957277273419298 0.0127228790755792 -0.026313498737927699 1.1860665533727301e-05 0.024258665835676398 -0.0793990278963701 0.00022386278145160001 -0.59381027253855301 -3.2076777958722699e-05 2.0119173158022701 0.64851322190094896 -0.00078162512346710003 0.18187552572483701 0.0025912665620621998 0.0013402303650358 -0.99999574455103202 0.019149013773664798 -0.0379400483522443 -1.22821099102762e-06 8.0596958121245503 -0.211499489460272 0.50882381680300104 -0.0001634498276431 10.329626593684001 -0.028585551727724399 0.080874504519746995 -0.0001634498275854 3; ...
2 6 0.72499999999999998 0.99933752597798198 0.016460501215875299 -0.032458588646418901 3.3090934289971001e-05 0.16996883738128299 -0.40224823587845998 0.0014708351956445999 -0.52875872789600498 -4.7905936600963701e-06 2.0092707109515802 0.64961261033322804 -0.000210653527348 0.249054836765743 0.0010299620983422 0.00055288976299519999 -0.99999931674525999 0.014897228106961299 -0.028318667623325099 -3.1352132428682399e-07 7.79801026895825 -0.31759364409958202 0.76178483543112196 -0.0010004785955783999 12.575098212998601 -0.098535420651336497 0.24927158593655499 -0.0010004785947041999 3; ...
3 5 0.84999999999999998 0.999633375626374 0.018404499520925301 -0.019859218576399801 1.29899647746842e-05 0.042794085949114997 -0.067264283326602003 0.00024494663850269999 -0.44754486857797698 -4.5712193180107597e-05 2.00935430538166 0.64891029633439201 -0.0010966841163164999 0.142145517035321 0.0019302758941809001 0.0019112975412509 -0.99999631048153403 0.026995942284438301 -0.027931709847252201 -1.2761964301866e-06 8.2318634234591297 -0.30814355675801502 0.38649267783630398 -0.00017886390942250001 10.0100414600987 -0.0405260544004988 0.059487590254818597 -0.00017886390937460001 3; ...
3 6 0.94999999999999996 0.99940936746820397 0.023937275907257 -0.024656068929277599 3.6109531883450399e-05 0.260764530772984 -0.31673159237652398 0.0015955919626564001 -0.382506544176551 -6.8753829222342596e-06 2.0076218528389802 0.64971694030390303 -0.00029457567890340001 0.203697747902361 0.00077310252737899997 0.00079412571625840005 -0.99999938583822601 0.020905656826631001 -0.020769058601208101 -3.3102761181356602e-07 7.9891775061098702 -0.46769743892660498 0.58395129672264201 -0.0010856864296409001 11.9492143059471 -0.13424942724137401 0.17650710714856899 -0.001085686428955 3; ...
4 5 0.47499999999999998 0.99964525454986597 0.018451354997577399 -0.019207091913500299 1.32254894109767e-05 0.055592504213713603 -0.078571695606271599 0.00026645520018489998 -0.69128777434008803 -3.9832872574155001e-05 2.0083546554221701 0.64905742572635305 -0.00098200067535660009 0.13184833111904701 0.0017253094561780001 0.0017688241246243 -0.99999694727958899 0.0258399994139593 -0.025813376623526799 -1.07733126195957e-06 8.2778997146437199 -0.31153519000695101 0.37790492284919702 -0.00019308751292039999 9.9886264442726098 -0.042245811526228201 0.059433285442804601 -0.0001930875128716 3; ...
4 6 0.59999999999999998 0.99930424095882797 0.026178031813095502 -0.026565827635294401 3.8133249742382599e-05 0.148887022535893 -0.20151231213881601 0.0013086577567779001 -0.61001375476210296 -1.48156266593016e-05 2.0118943578936799 0.64948208363148496 -0.00055209319728990005 0.26383244782340098 0.0012080216616320999 0.0012693849890092999 -0.99999846467152897 0.028400820595565701 -0.027641408335894201 -7.7878352477917101e-07 7.72692961781748 -0.44815282085034303 0.55005251980876702 -0.00090439676954979999 11.9096772008745 -0.12135761425116701 0.16357235055416799 -0.00090439676891319995 3; ...
1 5 0.14999999999999999 0.99999718939924298 0.0011901417883471001 -0.0020505501926045 2.14373335185109e-07 0.101712667677803 -0.17857145128845101 4.0775774526695399e-05 -0.90250000372660399 -2.2077560269879204e-09 2.0000058656061199 0.64999954994433795 -2.66235367863135e-07 0.00046887509413490002 4.6352541555991599e-06 2.7341137384295701e-06 -0.99999999998552003 0.0002226925175054 -0.00037966314327019998 -5.80579880250562e-12 8.8466909610437803 -0.075579827637138206 0.154158348827792 -2.6584844456034801e-05 8.9513810812021397 0.039724948304299797 -0.105119922830541 -2.6584844446730899e-05 3; ...
1 6 0.45000000000000001 0.99927177133182599 0.017685280777698799 -0.033810598846654098 3.5620202200785501e-05 0.13393076670739501 -0.32570020973713898 0.0013957907293653 -0.707512158252803 -6.9255825624456904e-06 2.0114400714326299 0.64948765583508805 -0.0002889443710719 0.28244504433517698 0.0012736879679789001 0.00070848128483549998 -0.99999893788605099 0.0177703770209428 -0.032644446781834598 -4.9406472546977104e-07 7.6532511474712202 -0.31765998490349501 0.738878308758809 -0.00095633963471230003 12.5648195493656 -0.096339910445577201 0.24121040039866501 -0.00095633963388250004 3];

sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=12;
optODE=odeset('RelTol',1e-11,'AbsTol',1e-13);lpopt=optimoptions('linprog','Display','none');rows=cell(0,24);bad=false;
for k=1:size(D,1)
 j=D(k,1);lam=D(k,2);t=D(k,3);x=D(k,4:22)';un=D(k,23:26)';u=D(k,27:30)';parts=sc{j,3};[xr,~]=traj_flat25(0,sc{j,2},sc{j,5},P);x0=traj_initial25(xr,sc{j,4});c=affine_design27(x0,P,G,parts,o,lam);of=o;of.fixedPlanes=c.planes;of.affineStages=c;
 tm=tic;b0=research_tube(x,u,P,H,parts,of,zeros(6,1),false);ms0=1000*toc(tm);tm=tic;b1=directional_tube28(x,u,P,H,parts,o,c);ms1=1000*toc(tm);
 [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,65),x,optODE);hh=min(c.C*Y'+c.offset,[],2);gg=inf(numel(c.planes)+3,1);
 for l=1:size(Y,1),gg=min(gg,gaps(Y(l,:)',zeros(6,1),u,P,G,c.planes,o));end
 e=NaN;if b1.tubeValid,e=max(blocknorm(Y(end,:)'-b1.endCenter)-b1.endRadius);bad=bad||e>1e-8||any(hh<b1.stageLower-1e-8)||any(gg<b1.intervalLower-1e-8)||any(c.C*Y(end,:)'+c.offset<b1.stageTerminal-1e-8);end
 [A,b,~]=affine_rows27(x,P,o,c);S=[20;1;1;1];AS=A.*S';ss=max(1,abs(b)+sum(abs(AS),2));AA=-AS./ss;bb=b./ss-1e-5;lo=[0;-1;-1;-1];hi=ones(4,1);
 [z1,~,f1]=linprog([1;0;0;0],AA,bb,[],[],lo,hi,lpopt);[z2,~,f2]=linprog([-1;0;0;0],AA,bb,[],[],lo,hi,lpopt);tl=NaN;tu=NaN;if f1>0&&~isempty(z1),tl=20*z1(1);end;if f2>0&&~isempty(z2),tu=20*z2(1);end
 nomT=min(20,max(0,un(1)));nomPossible=isfinite(tl)&&isfinite(tu)&&nomT>=tl-1e-7&&nomT<=tu+1e-7;
 rows(end+1,:)={sc{j,1},lam,t,H,b0.passed,b1.passed,b0.tubeValid,b1.tubeValid,min(b0.stageLower),min(b1.stageLower),min(hh),min(b0.intervalLower),min(b1.intervalLower),min(gg),ms0,ms1,e,nomT,u(1),tl,tu,nomPossible,x(10),D(k,31)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact logged REV027 rejected (ProbeCode=1), first intervention (2), and peak thrust (3) candidates at fixed historical H=.025; same fixed planes/stages and inputs. Compare old and second-order interval bounds, numerical independent ODE, full-box point LP thrust range (not an interval-feasibility proof). No new global certificate.','cases',cell2table(rows,'VariableNames',{'Case','Lambda','Time','Dt','OldPass','NewPass','OldValid','NewValid','OldStage','NewStage','ODEStage','OldPhysical','NewPhysical','ODEPhysical','OldMs','NewMs','EndpointExcess','NominalT','ProposedT','PointMinT','PointMaxT','NominalTPointPossible','LoadZ','ProbeCode'}));
end

function r=affine_repair28(P,H)
% Same stages and fixed planes, two independently selected metrics.
% A stopped test is not an emergency policy; no joint recursive proof.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);modes={'DIRECTIONAL_INPUT_METRIC','DIRECTIONAL_ACCEL_METRIC'};gains=[6 6];
rows=cell(0,79);summary=cell(0,17);bad=false;lpopt=optimoptions('linprog','Display','none');
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,~]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:2
  x=x0;o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=max(4,ceil(H/(.025/12)));lam=gains(j);tm=tic;c=[];
  if lam>0,c=affine_design27(x,P,G,parts,o,lam);o.fixedPlanes=c.planes;h0=c.C*x+c.offset;gg=gaps(x,zeros(6,1),[P.gravity*(P.m+P.mL);0;0;0],P,G,c.planes,o);bad=bad||abs(min(h0(c.base))-min(gg(1:numel(c.planes))))>1e-9;end
  setup=1000*toc(tm);tt=zeros(0,1);done=0;inter=0;miss=0;first=NaN;last='COMPLETE';minPhys=inf;maxErr=0;
  for step=1:N
   t=(step-1)*H;xstart=x;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nom=min([20;1;1;1],max([0;-1;-1;-1],un));nomms=1000*toc(tm);
   tm=tic;planems=0;qpms=0;certms=0;ini=NaN;point=NaN;flag=NaN;nev=1;of=o;candidate=[];
   [u,bb,st,flag,ini,point,qpms,certms,candidate]=affine_candidate28(x,un,P,H,parts,o,c,qopt,j);
   cbfms=1000*toc(tm);total=nomms+cbfms;tt(end+1,1)=total;onTime=total<1000*H;miss=miss+~onTime;cert=~isempty(u);apply=cert&&onTime;if ~onTime,st='DEADLINE';end
   tube=NaN;stage=NaN;terminal=NaN;if ~isempty(bb)&&isfield(bb,'intervalLower'),tube=min(bb.intervalLower);if isfield(bb,'stageLower'),stage=min(bb.stageLower);terminal=min(bb.stageTerminal);end;end
   corr=NaN;phys=nan(1,9);actualStage=NaN;nextStage=NaN;err=norm(x(8:10)-p);uu=nan(4,1);if cert,uu=u;end
   limitInit='';limitTube='';lpMargin=NaN;lpFlag=NaN;rejectedODEStage=NaN;rejectedODEPhysical=NaN;
   if ~apply&&lam>0
    % OFFLINE diagnosis only. The LP ranges over the full physical input box.
    [AA,dd,hh]=affine_rows27(x,P,o,c);labels=[c.labels;{'BODY_ENERGY';'CABLE_ENERGY'}];[~,ix]=min(hh);limitInit=labels{ix};
    if ~isempty(bb)&&isfield(bb,'stageLower'),[~,ix]=min(bb.stageLower);limitTube=c.labels{ix};end
    SS=[20;1;1;1];AA=AA.*SS';ss=max(1,abs(dd)+sum(abs(AA),2));
    [vv,~,lpFlag]=linprog([zeros(4,1);-1],[-AA./ss,ones(size(AA,1),1)],dd./ss,[],[],[0;-1;-1;-1;-inf],[1;1;1;1;inf],lpopt);if lpFlag>0&&~isempty(vv),lpMargin=vv(5);end
    if ~isempty(candidate)
     [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,candidate,P),linspace(0,H,33),x,optODE);rejectedODEStage=inf;rejectedODEPhysical=inf;
     for ll=1:size(Y,1),yy=Y(ll,:)';rejectedODEStage=min(rejectedODEStage,min(c.C*yy+c.offset));rejectedODEPhysical=min(rejectedODEPhysical,min(gaps(yy,zeros(6,1),candidate,P,G,c.planes,o)));end
    end
   end
   if apply
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,optODE);phys=inf(1,9);actualStage=inf;
    for l=1:size(X,1)
     xx=X(l,:)';gv=gaps(xx,zeros(6,1),u,P,G,bb.planes,of);phys=min(phys,group_min16(gv,bb.planes));bad=bad||any(gv<bb.intervalLower-1e-7);
     if lam>0,hs=c.C*xx+c.offset;actualStage=min(actualStage,min(hs));bad=bad||any(hs<bb.stageLower-1e-7);end
    end
    xn=traj_normalize25(X(end,:)');if dot(xn(1:4),X(end,1:4)')<0,xn(1:4)=-xn(1:4);end; if lam>0,nextStage=min(c.C*xn+c.offset);bad=bad||nextStage< -1e-7||any(c.C*xn+c.offset<bb.stageTerminal-1e-7);else,actualStage=NaN;end
    [xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);err=norm(xn(8:10)-xrn(8:10));maxErr=max(maxErr,err);corr=norm((u-nom)./[20;1;1;1]);if corr>1e-6,inter=inter+1;if isnan(first),first=t;end;end
    minPhys=min(minPhys,min(phys));bad=bad||min(phys)<-1e-7;done=done+1;x=xn;
   end
   candLog=nan(4,1);if ~isempty(candidate),candLog=candidate;elseif cert,candLog=u;end
   rows(end+1,:)=[{sc{k,1},modes{j},H,lam,step,t,st,cert,onTime,apply,nev,ini,point,tube,stage,terminal,actualStage,nextStage,nomms,planems,qpms,certms,cbfms,total,corr,err},num2cell(uu'),num2cell(x(8:10)'),{flag},num2cell(phys),{limitInit,limitTube,lpMargin,lpFlag,rejectedODEStage,rejectedODEPhysical},num2cell(xstart'),num2cell(un'),num2cell(p'),num2cell(candLog')]; %#ok<AGROW>
   if ~apply,last=st;break;end
  end
  v=sort(tt);if ~isfinite(minPhys),minPhys=NaN;end
  summary(end+1,:)={sc{k,1},modes{j},H,lam,N,done,inter,first,miss,done==N&&strcmp(last,'COMPLETE'),last,median(v),v(max(1,ceil(.95*numel(v)))),max(v),setup,minPhys,maxErr}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV028: same fixed lambda=6 and planes, directional second-order real-arithmetic interval enclosure; compare normalized input cost vs exact physical acceleration mass metric. Full box one QP, all physical gates. No joint recursive guarantee, no HLC or reference correction; deadline includes research nominal controller.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Lambda','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','PointNormalized','PhysicalTubeLower','StageTubeLower','StageTerminalLower','ODEStageMin','NextStage','NominalMs','PlaneMs','QPms','CertMs','CBFMs','TotalMs','ScaledCorrection','TrackingError','Thrust','TauX','TauY','TauZ','LoadX','LoadY','LoadZ','QPFlag','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','LimitingInitialStage','LimitingTubeStage','OfflineJointPointMargin','OfflineLPFlag','RejectedCandidateODEStageMin','RejectedCandidateODEPhysicalMin','StartQ0','StartQ1','StartQ2','StartQ3','StartWx','StartWy','StartWz','StartLoadX','StartLoadY','StartLoadZ','StartVx','StartVy','StartVz','StartCableX','StartCableY','StartCableZ','StartCableWx','StartCableWy','StartCableWz','NominalThrust','NominalTauX','NominalTauY','NominalTauZ','ReferenceX','ReferenceY','ReferenceZ','ProposedThrust','ProposedTauX','ProposedTauY','ProposedTauZ'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','Lambda','PlannedSteps','AppliedSteps','Interventions','FirstInterventionTime','DeadlineMisses','Completed','StopReason','MedianMs','P95Ms','MaxMs','OfflineSetupMs','MinSampledPhysicalGap','MaxTrackingError'}));
end




function [f,f2]=jet2_raw29(x,u,P)
% Exact first/second time derivative for constant actual held input.
[f,d]=CBF_COMMON_MODEL(x,u,P);f2=second28(x,u,P,zeros(6,1),f,d,zeros(6,1));
end

function [f0,B,a0,A]=jet2_affine29(x,P)
% f=f0+B*u; x''=a0+A*u. G_T depends only on Q,q, and all
% input vector fields have zero Q,q components; G_tau is constant.
% Thus D G_i G_j=0 and the quadratic input term vanishes identically.
[f0,a0]=jet2_raw29(x,zeros(4,1),P);B=zeros(19,4);A=B;
for j=1:4,e=zeros(4,1);e(j)=1;[f,a]=jet2_raw29(x,e,P);B(:,j)=f-f0;A(:,j)=a-a0;end
end

function [r,D2,ok]=uniform_second29(x,P,H)
% Uniform first-exit radius over the ENTIRE actual input box, not local
% search. At fixed x,y f and x'' differences are affine in u; convex
% block norms are bounded by max at box vertices. Offline diagnosis.
U=zeros(4,16);F=zeros(19,16);V=zeros(6,16);aux=cell(16,1);
for j=1:16
 bit=zeros(4,1);for k=1:4,bit(k)=double(bitget(uint16(j-1),k));end;U(:,j)=[20*bit(1);2*bit(2:4)-1];
 [F(:,j),aux{j}]=CBF_COMMON_MODEL(x,U(:,j),P);V(:,j)=blocknorm(F(:,j));
end
v=max(V,[],2);r=H*v+1e-12;ok=false;D2=inf(6,1);
for it=1:25
 D=zeros(6,16);for j=1:16,D(:,j)=variation(x,U(:,j),P,r);end
 need=H*(v+max(D,[],2))+1e-12;
 if all(r>=need),ok=true;break;end
 r=max(r,need)*1.05+1e-12;if any(~isfinite(r))||max(r)>1e4,return;end
end
if ~ok,return;end
D2=zeros(6,1);
for j=1:16,[~,d2]=second28(x,U(:,j),P,r,F(:,j),aux{j},D(:,j));D2=max(D2,d2);end
ok=all(isfinite(D2));
end

function [AA,bb,h,physicalOK]=direct_rows29(x,P,H,o,c,D2,r,retain)
if nargin<8,retain=true;end
% All affine stages: quadratic Taylor lower polynomial with a uniform
% remainder if D2 is supplied. Its Bernstein coefficients are affine in
% actual input. Endpoint exponential retention is a sufficient condition,
% not the only possible safe transition. Point angle/tension rows retained.
[f0,B,a0,A]=jet2_affine29(x,P);h=c.C*x+c.offset;V=c.C*B;d=c.C*f0;Z=c.C*A;z=c.C*a0;L=c.blockNorm*D2;
target=o.margin*ones(size(h));if retain,target=max(target,exp(-c.lambda*H)*h);end
AA=[H/2*V; H*V+.5*H^2*Z];bb=[h+H/2*d-o.margin;h+H*d+.5*H^2*(z-L)-target];
[ap,bp,hp]=affine_rows27(x,P,o,c);AA=[AA;ap(end-2:end,:)];bb=[bb;bp(end-2:end)];h=[h;hp(end-1:end)];physicalOK=true;
if ~isempty(r)
 % For all y in the uniform ball, geometry is covered by the base stage
 % Bernstein bounds; body/cable energy from the radius, tension affine T.
 G=CBF_COMMON_GEOMETRY(P);g0=gaps(x,r,zeros(4,1),P,G,c.planes,o);g1=gaps(x,r,[20;0;0;0],P,G,c.planes,o);
 physicalOK=all(g0(end-2:end-1)>=o.margin);
 AA=[AA; (g1(end)-g0(end))/20,0,0,0];bb=[bb;g0(end)-o.margin];
end
end

function [u,bb,st,flag,init,point,qpms,certms,candidate,physicalOK]=direct_candidate29(x,un,P,H,parts,o,c,qopt,uniform,useUniform,retain)
if nargin<11,retain=true;end
% Single full-box QP, no future input sequence and no method switch.
% Without uniform remainder rows are a PROPOSAL ONLY. Final exact-model
% directional tube verifies each accepted hold. Uniform branch is offline.
u=[];bb=[];candidate=[];st='INITIAL_STAGE';flag=-9;point=NaN;qpms=0;certms=0;init=NaN;physicalOK=true;D2=zeros(6,1);rr=[];
if useUniform
 if isempty(uniform)||~uniform.ok,st='UNIFORM_RADIUS';physicalOK=false;return;end
 D2=uniform.D2;rr=uniform.r;
end
[A,b,h,physicalOK]=direct_rows29(x,P,H,o,c,D2,rr,retain);init=min(h);if init<o.margin,return;end
if ~physicalOK,st='UNIFORM_ANGLE_BOUND';return;end
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);z0=min(hi,max(lo,un./S));AS=A.*S';scale=max(1e-6,abs(b)+sum(abs(AS),2));reserve=1e-7*scale;W=accel_metric28(x,P);tm=tic;
if all(AS*z0+b>=reserve),z=z0;flag=1;else,[z,~,flag]=quadprog(2*W,-2*W*(un./S),-AS./scale,(b-reserve)./scale,[],[],lo,hi,[],qopt);end
qpms=1000*toc(tm);st='DIRECT_QP';if flag<=0||isempty(z)||any(~isfinite(z)),return;end
z=min(hi,max(lo,z));v=S.*z;candidate=v;point=min((A*v+b)./scale);if point<0,st='DIRECT_RESIDUAL';return;end
tm=tic;bb=directional_tube28(x,v,P,H,parts,o,c);certms=1000*toc(tm);st='INTERVAL_REJECT';
% Direct proposal includes an exponential endpoint target; certification
% checks the actual lower bound against that target too, not just h>=0.
if bb.passed&&(~retain||all(bb.stageTerminal>=max(o.margin,exp(-c.lambda*H)*(c.C*x+c.offset)))),u=v;st='CERTIFIED';elseif bb.passed,st='DECAY_REJECT';end
end

function r=direct_zoh_rows29(P)
% Actual REV028 rejected/deadline snapshots, historical H=25ms.
H=.025;D=[ ...
1 1 0.29999999999999999 1 3.6378424395973094e-30 9.16682073050807e-17 6.1787587173572492e-30 1.4361191014339299e-30 7.7594498594614294e-16 9.1444377971054797e-29 -0.80500000000000105 -1.2757200129648001e-32 2 0.65000000000000002 -2.6598439494978401e-31 0 -7.9045015812058591e-18 4.5407798128030904e-31 -1 5.5836879688711098e-30 1.0945923311478299e-16 5.5667572263493598e-48 8.8486200000000004 1.1307906060187099e-30 3.8237147333674997e-17 1.8622374697451499e-29 8.8486200029072108 0.11853750136534499 -0.266547488769037 0; ...
1 2 0.375 0.99989220813125601 0.0057256089873957998 -0.0135199659838393 6.3183045901286796e-06 0.27768570645659701 -0.68315386735042705 0.00074688627143239998 -0.75625013754739701 -6.0650597066506101e-08 2.0001749093005898 0.64998881283227405 -4.9118167709584701e-06 0.010552261494497599 7.4699214943436406e-05 3.2581058627150598e-05 -0.99999999667925099 0.0017456416659117999 -0.0040452413660123001 -1.40018409550423e-09 8.8050251554201306 -0.23404281375106001 0.661762241059351 -0.00049086901351709999 9.6034819844329995 0.0034979819772503998 -0.050860146126795 -0.00049086901349099999; ...
2 2 2.125 0.99982670053484801 0.0059548826511209001 -0.017638260285367101 6.6571295581998498e-06 -0.044434714204962297 0.12770459559771299 4.2622319343903697e-05 0.029937756519201299 -0.12520694407867899 2.95145211724632 0.12867734282403701 -0.18397380438905001 1.0165757051457001 0.0145322735660445 0.0050315903378125998 -0.99988174106924999 -0.011386833939145 0.033386947266599201 2.5131526236468199e-06 0.70817628311603897 -0.52281317154725104 1.6318009551939301 -3.8324038656893497e-05 8.8470990642695106 0.0024950363679205 -0.0078905551150125 -3.83240386399031e-05; ...
3 2 2.3250000000000002 0.99983709821941402 0.0098452892785273003 -0.015127697405015199 8.6270655656091898e-06 -0.063741635348773903 0.094407183577275303 3.13292527024574e-05 0.245592523044627 -0.18138750710356499 2.7427902304774499 0.241295380405666 -0.27619406815700898 0.81152027267582505 0.012651044582477299 0.0083595925151869008 -0.99988502753264197 -0.0203055083142216 0.031087580894872301 2.9939618341434699e-06 2.4207941911965301 -0.78196125004268902 1.27529501670297 -3.4284587179188998e-05 8.8454220068523206 0.0023223181938820002 -0.0032485763125940999 -3.4284587164923303e-05; ...
4 2 1.9750000000000001 0.99985845142375696 0.0093771796003942007 -0.0139694503661999 8.7002703672775296e-06 -0.0622263943460451 0.090044204641457196 3.3879350161926099e-05 0.0156490084248113 -0.18908207308476699 2.7445736016944799 0.24685744549316499 -0.28144723079140699 0.79661049268120399 0.011878769646593 0.0081127142890358005 -0.999896533996667 -0.019472845768611802 0.028820285597214002 2.4975519413560902e-06 2.4738299732787601 -0.798821434495119 1.2604558825828001 -3.6045120782718501e-05 8.8481288021991507 0.0029565833125335 -0.0045953373365439998 -3.6045120773708903e-05; ...
7 1 1.875 0.99940114970259897 -0.0093688498331598001 -0.033298784810650801 -0.00087037696474779995 -0.69260046523982199 -0.45511833548216901 -0.0020015610612298998 -0.032628250584181603 0.24468358516213001 2.9564184483262701 0.40383031921871698 -0.273200898048231 0.94524052344081899 0.0109502636408602 0.039774235546668799 -0.99914868859087902 -0.062659672037810907 0.023505355125953802 0.0002489795620657 0.98257076920626296 0.44085719018666297 1.07544574665452 0.0027131385390992998 9.03927196277359 0.026670786986295901 0.20995280856234699 0.0027131385390973999; ...
7 2 1.9750000000000001 0.99920555762627605 -0.0102584004550971 -0.038491835383738703 -0.0011821326728578001 -0.64663771873389397 -0.39165274308561099 -0.0013677095889348999 -0.017037782090596299 0.226875069528541 2.4518272236279501 0.34865815203748501 -0.31065822782909203 0.354065085067921 0.0084460108131022994 0.037106999741207798 -0.99927560536198001 -0.066458104855170605 0.029586185706742499 0.00053693766790589999 5.5103652999744996 0.40988237794145499 1.2121654939939099 0.0028158965774839999 8.7500314953605596 0.062071126367660497 0.185713123861279 0.0028158965774490998; ...
8 1 0.90000000000000002 0.94155536836702303 -0.042304982062679602 -0.32356361333727401 0.083608402185687894 0.65893921214102702 -0.24819614581033 -0.227900133483284 -1.45104793376049 -0.28791213523957998 2.2191817638673799 -1.32095544136387 -0.57703478705014899 0.236876130566921 -0.67034568678221496 -0.043818462583005501 -0.74075407697112405 -0.311136369741565 1.27093269260744 0.206382403517648 6.9624084818017602 -0.11051360854461199 -1.2139151970147299 0.0096993033896403003 6.96240848180254 -0.22843142865067001 -0.99999999999499001 0.0096993033896401997; ...
8 2 0.92500000000000004 0.94120231897126505 -0.0393020239578366 -0.32584711512194497 0.080107448109627999 0.38656089463676202 -0.097675728286695906 -0.220088948069252 -1.48738919605239 -0.29805112040951998 2.22784584685667 -1.25570489325012 -0.56268790434773597 0.071792344720917306 -0.69439634201985501 -0.052719783312609202 -0.71765893336383402 -0.30287067416385599 1.17137706338315 0.20700298760195801 7.5963550451109203 0.076202450799641705 -1.1868968605779899 0.0104072992746109 7.5963550451132402 0.060142468931038598 -0.999999999995558 0.0104072992745827 ];
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=12;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);optODE=odeset('RelTol',1e-11,'AbsTol',1e-13);rows=cell(0,26);bad=false;maxAff=0;
% Exact input-affinity identity tested independently on 1000 random inputs.
for j=1:1000
 x=sample(P,j);u=[20*rand;2*rand(3,1)-1];[f,a]=jet2_raw29(x,u,P);[f0,B,a0,A]=jet2_affine29(x,P);
 e=max(norm(f-f0-B*u,inf)/(1+norm(f,inf)),norm(a-a0-A*u,inf)/(1+norm(a,inf)));maxAff=max(maxAff,e);bad=bad||e>1e-10;
end
for k=1:size(D,1)
 j=D(k,1);kind=D(k,2);t=D(k,3);x=D(k,4:22)';un=D(k,23:26)';old=D(k,27:30)';parts=sc{j,3};[xr,~]=traj_flat25(0,sc{j,2},sc{j,5},P);x0=traj_initial25(xr,sc{j,4});c=affine_design27(x0,P,G,parts,o,6);
 tm=tic;[rr,D2,ok]=uniform_second29(x,P,H);offms=1000*toc(tm);uniform=struct('r',rr,'D2',D2,'ok',ok);
 for m=1:5
  tm=tic;u=[];cand=[];bb=[];status='';phys=true;
  if m==1,cand=old;bb=directional_tube28(x,cand,P,H,parts,o,c);if bb.passed,u=cand;end;status='OLD_REPLAY';
  elseif m==2,[u,bb,status,~,~,~,~,~,cand]=affine_candidate28(x,un,P,H,parts,o,c,qopt,2);
  else,[u,bb,status,~,~,~,~,~,cand,phys]=direct_candidate29(x,un,P,H,parts,o,c,qopt,uniform,m==4,m~=5);end
  ms=1000*toc(tm);lower=NaN;physLower=NaN;terminal=NaN;odeStage=NaN;odePhys=NaN;T=NaN;cost=NaN;decay=NaN;robustPolynomial=NaN;
  if ~isempty(bb),lower=min(bb.stageLower);physLower=min(bb.intervalLower);terminal=min(bb.stageTerminal);decay=min(bb.stageTerminal-max(o.margin,exp(-6*H)*(c.C*x+c.offset)));end
  if ~isempty(cand)
   T=cand(1);v=(cand-un)./[20;1;1;1];cost=v'*accel_metric28(x,P)*v;[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,cand,P),linspace(0,H,65),x,optODE);odeStage=min(min(c.C*Y'+c.offset));odePhys=inf;
   for l=1:size(Y,1),odePhys=min(odePhys,min(gaps(Y(l,:)',zeros(6,1),cand,P,G,c.planes,o)));end
   if ~isempty(bb)&&bb.tubeValid,bad=bad||odeStage<lower-1e-8||odePhys<physLower-1e-8;end
   if m==4&&ok&&phys,[Ar,br]=direct_rows29(x,P,H,o,c,D2,rr);robustPolynomial=min(Ar*cand+br);if robustPolynomial>=0,bad=bad||odeStage<o.margin-1e-8||odePhys<o.margin-1e-8;end;end
  end
  % Reference endpoint fixed-plane margin: a safety filter cannot track an
  % unsafe reference. This is a geometric witness, not a route planner.
  [xe,ue]=traj_flat25(sc{j,5},sc{j,2},sc{j,5},P);gg=gaps(xe,zeros(6,1),ue,P,G,c.planes,o);refGap=min(gg(1:numel(c.planes)));
  rows(end+1,:)={sc{j,1},kind,t,m,status,~isempty(cand),~isempty(u),ok,phys,offms,ms,max(rr),max(D2),maxAff,lower,terminal,decay,physLower,odeStage,odePhys,T,cost,robustPolynomial,refGap,min(c.C*x+c.offset),H}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Exact raw-ZOH xddot input-affinity; 1000 finite identity tests; replay nine actual REV028 stop states. Methods 1 old candidate, 2 point acceleration QP, 3 direct Bernstein proposal, 4 full-box uniform sufficient certificate plus final tube, 5 nonnegative-only Bernstein proposal. Uniform radius time separate, not online. Reference final fixed-plane gap is geometry only. No joint recursive proof, no directed rounding.','cases',cell2table(rows,'VariableNames',{'Case','OriginalMetric','Time','MethodID','Status','Candidate','Accepted','UniformRadiusValid','UniformAngleOK','UniformOfflineMs','CandidateAndCertMs','UniformRadiusMax','UniformSecondMax','MaxRelativeAffineError','StageLower','StageTerminal','DecayReserve','PhysicalLower','ODEStageMin','ODEPhysicalMin','Thrust','AccelCost','UniformRowMin','ReferenceEndFixedGap','InitialStage','Dt'}));
end

function r=direct_zoh_trajectory29(P,H)
% Same fixed stages and acceleration metric; point vs direct discrete proposal.
% A stopped test is not an emergency policy; no joint recursive proof.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);modes={'POINT_ACCEL','DIRECT_ZOH_DECAY','DIRECT_ZOH_NONNEG'};gains=[6 6 6];
% Warm up both QP paths and the exact directional enclosure before timing.
[xw,uw]=traj_flat25(0,sc{1,2},sc{1,5},P);ow=opts();ow.geometryMode=1;ow.planeMode='CLOSEST';cw=affine_design27(xw,P,G,sc{1,3},ow,6);
zw=quadprog(eye(4),zeros(4,1),[1 0 0 0],.1,[],[],[0;-1;-1;-1],ones(4,1),[],qopt); %#ok<NASGU>
affine_candidate28(xw,uw,P,H,sc{1,3},ow,cw,qopt,2);direct_candidate29(xw,uw,P,H,sc{1,3},ow,cw,qopt,[],false);
rows=cell(0,79);summary=cell(0,17);bad=false;lpopt=optimoptions('linprog','Display','none');
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,~]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:numel(modes)
  x=x0;o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=max(4,ceil(H/(.025/12)));lam=gains(j);tm=tic;c=[];
  if lam>0,c=affine_design27(x,P,G,parts,o,lam);o.fixedPlanes=c.planes;h0=c.C*x+c.offset;gg=gaps(x,zeros(6,1),[P.gravity*(P.m+P.mL);0;0;0],P,G,c.planes,o);bad=bad||abs(min(h0(c.base))-min(gg(1:numel(c.planes))))>1e-9;end
  setup=1000*toc(tm);tt=zeros(0,1);done=0;inter=0;miss=0;first=NaN;last='COMPLETE';minPhys=inf;maxErr=0;
  for step=1:N
   t=(step-1)*H;xstart=x;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nom=min([20;1;1;1],max([0;-1;-1;-1],un));nomms=1000*toc(tm);
   tm=tic;planems=0;qpms=0;certms=0;ini=NaN;point=NaN;flag=NaN;nev=1;of=o;candidate=[];
   if j==1
    [u,bb,st,flag,ini,point,qpms,certms,candidate]=affine_candidate28(x,un,P,H,parts,o,c,qopt,2);
   else
    [u,bb,st,flag,ini,point,qpms,certms,candidate]=direct_candidate29(x,un,P,H,parts,o,c,qopt,[],false,j==2);
   end
   cbfms=1000*toc(tm);total=nomms+cbfms;tt(end+1,1)=total;onTime=total<1000*H;miss=miss+~onTime;cert=~isempty(u);apply=cert&&onTime;if ~onTime,st='DEADLINE';end
   tube=NaN;stage=NaN;terminal=NaN;if ~isempty(bb)&&isfield(bb,'intervalLower'),tube=min(bb.intervalLower);if isfield(bb,'stageLower'),stage=min(bb.stageLower);terminal=min(bb.stageTerminal);end;end
   corr=NaN;phys=nan(1,9);actualStage=NaN;nextStage=NaN;err=norm(x(8:10)-p);uu=nan(4,1);if cert,uu=u;end
   limitInit='';limitTube='';lpMargin=NaN;lpFlag=NaN;rejectedODEStage=NaN;rejectedODEPhysical=NaN;
   if ~apply&&lam>0
    % OFFLINE diagnosis only. The LP ranges over the full physical input box.
    [AA,dd,hh]=affine_rows27(x,P,o,c);labels=[c.labels;{'BODY_ENERGY';'CABLE_ENERGY'}];[~,ix]=min(hh);limitInit=labels{ix};
    if ~isempty(bb)&&isfield(bb,'stageLower'),[~,ix]=min(bb.stageLower);limitTube=c.labels{ix};end
    SS=[20;1;1;1];AA=AA.*SS';ss=max(1,abs(dd)+sum(abs(AA),2));
    [vv,~,lpFlag]=linprog([zeros(4,1);-1],[-AA./ss,ones(size(AA,1),1)],dd./ss,[],[],[0;-1;-1;-1;-inf],[1;1;1;1;inf],lpopt);if lpFlag>0&&~isempty(vv),lpMargin=vv(5);end
    if ~isempty(candidate)
     [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,candidate,P),linspace(0,H,33),x,optODE);rejectedODEStage=inf;rejectedODEPhysical=inf;
     for ll=1:size(Y,1),yy=Y(ll,:)';rejectedODEStage=min(rejectedODEStage,min(c.C*yy+c.offset));rejectedODEPhysical=min(rejectedODEPhysical,min(gaps(yy,zeros(6,1),candidate,P,G,c.planes,o)));end
    end
   end
   if apply
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,optODE);phys=inf(1,9);actualStage=inf;
    for l=1:size(X,1)
     xx=X(l,:)';gv=gaps(xx,zeros(6,1),u,P,G,bb.planes,of);phys=min(phys,group_min16(gv,bb.planes));bad=bad||any(gv<bb.intervalLower-1e-7);
     if lam>0,hs=c.C*xx+c.offset;actualStage=min(actualStage,min(hs));bad=bad||any(hs<bb.stageLower-1e-7);end
    end
    xn=traj_normalize25(X(end,:)');if dot(xn(1:4),X(end,1:4)')<0,xn(1:4)=-xn(1:4);end; if lam>0,nextStage=min(c.C*xn+c.offset);bad=bad||nextStage< -1e-7||any(c.C*xn+c.offset<bb.stageTerminal-1e-7);else,actualStage=NaN;end
    [xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);err=norm(xn(8:10)-xrn(8:10));maxErr=max(maxErr,err);corr=norm((u-nom)./[20;1;1;1]);if corr>1e-6,inter=inter+1;if isnan(first),first=t;end;end
    minPhys=min(minPhys,min(phys));bad=bad||min(phys)<-1e-7;done=done+1;x=xn;
   end
   candLog=nan(4,1);if ~isempty(candidate),candLog=candidate;elseif cert,candLog=u;end
   rows(end+1,:)=[{sc{k,1},modes{j},H,lam,step,t,st,cert,onTime,apply,nev,ini,point,tube,stage,terminal,actualStage,nextStage,nomms,planems,qpms,certms,cbfms,total,corr,err},num2cell(uu'),num2cell(x(8:10)'),{flag},num2cell(phys),{limitInit,limitTube,lpMargin,lpFlag,rejectedODEStage,rejectedODEPhysical},num2cell(xstart'),num2cell(un'),num2cell(p'),num2cell(candLog')]; %#ok<AGROW>
   if ~apply,last=st;break;end
  end
  v=sort(tt);if ~isfinite(minPhys),minPhys=NaN;end
  summary(end+1,:)={sc{k,1},modes{j},H,lam,N,done,inter,first,miss,done==N&&strcmp(last,'COMPLETE'),last,median(v),v(max(1,ceil(.95*numel(v)))),max(v),setup,minPhys,maxErr}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV029: same lambda=6, fixed planes, physical acceleration metric, and final directional enclosure. Compare exact continuous point rows vs direct one-hold affine Taylor-Bernstein proposals with and without endpoint decay (zero proposal remainder, NOT a proof); full-box one QP. No recursive guarantee, HLC or reference correction. Warm-up excluded, measured deadline includes research nominal controller.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Lambda','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','PointNormalized','PhysicalTubeLower','StageTubeLower','StageTerminalLower','ODEStageMin','NextStage','NominalMs','PlaneMs','QPms','CertMs','CBFMs','TotalMs','ScaledCorrection','TrackingError','Thrust','TauX','TauY','TauZ','LoadX','LoadY','LoadZ','QPFlag','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','LimitingInitialStage','LimitingTubeStage','OfflineJointPointMargin','OfflineLPFlag','RejectedCandidateODEStageMin','RejectedCandidateODEPhysicalMin','StartQ0','StartQ1','StartQ2','StartQ3','StartWx','StartWy','StartWz','StartLoadX','StartLoadY','StartLoadZ','StartVx','StartVy','StartVz','StartCableX','StartCableY','StartCableZ','StartCableWx','StartCableWy','StartCableWz','NominalThrust','NominalTauX','NominalTauY','NominalTauZ','ReferenceX','ReferenceY','ReferenceZ','ProposedThrust','ProposedTauX','ProposedTauY','ProposedTauZ'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','Lambda','PlannedSteps','AppliedSteps','Interventions','FirstInterventionTime','DeadlineMisses','Completed','StopReason','MedianMs','P95Ms','MaxMs','OfflineSetupMs','MinSampledPhysicalGap','MaxTrackingError'}));
end



function r=joint_energy_boundary29(P,H)
% Exact outward-boundary counterexample for the physical energy set, not
% for a stronger joint CBF set. q=-b3, so thrust has zero tangential
% acceleration at this instant. Torque cannot enter E_dot directly.
% Geometry far from obstacle; body and tension are positive even at T=0.
o=opts();o.geometryMode=1;G=CBF_COMMON_GEOMETRY(P);parts=obs([10;10;10],.4);cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);
rows=cell(0,15);bad=false;odeopt=odeset('RelTol',1e-11,'AbsTol',1e-13);
for theta=[15 25 30 35]
 th=theta*pi/180;speed=sqrt((cos(th)-cosd(o.cableDeg))/cl);x=hover(P);x(1:4)=[cos(th/2);0;-sin(th/2);0];x(14:16)=[sin(th);0;-cos(th)];x(17:19)=[0;-speed;0];pl=makeplanes(x,P,G,parts,o);
 [~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);expected=-sin(th)*speed;E=-x(16)-cosd(o.cableDeg)-cl*dot(d.pTdot,d.pTdot);
 for j=1:16
  bit=zeros(4,1);for k=1:4,bit(k)=double(bitget(uint16(j-1),k));end;u=[20*bit(1);2*bit(2:4)-1];[f,a]=CBF_COMMON_MODEL(x,u,P);qd=f(14:16);qdd=cross(f(17:19),x(14:16))+cross(x(17:19),qd);Ed=-qd(3)-2*cl*dot(qd,qdd);gg=gaps(x,zeros(6,1),u,P,G,pl,o);
  small=min(H,1e-3);[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 small],x,odeopt);y=Y(end,:)';[~,dd]=CBF_COMMON_MODEL(y,u,P);Esmall=-y(16)-cosd(o.cableDeg)-cl*dot(dd.pTdot,dd.pTdot);
  bad=bad||abs(E)>1e-10||abs(Ed-expected)>1e-10||expected>=0||gg(end-2)<=0||gg(end)<=0||min(gg(1:end-3))<=0||Esmall>=0;
  rows(end+1,:)={theta,speed,H,E,expected,Ed,u(1),u(2),u(3),u(4),gg(end-2),gg(end),min(gg(1:end-3)),small,Esmall}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Analytic all-input instantaneous counterexample: at E=0, q=-b3 and outward cable rate, E_dot=-sin(theta)*thetaDot<0 independently of T and torque. Therefore the intersection of raw physical geometry/body-energy/cable-energy/tension alone is NOT controlled invariant. Does not exclude a stronger coupled internal safe set. 64 vertex ODE checks are illustrative, not the all-input proof. Exact model, zero disturbance.','cases',cell2table(rows,'VariableNames',{'CableAndBodyTiltDeg','OutwardRateRadS','Dt','InitialCableEnergy','AnalyticEdot','ExactModelEdot','T','TauX','TauY','TauZ','BodyEnergy','TensionMargin','GeometryMin','ODEProbeSeconds','ODECableEnergy'}));
end

function b=directional_tube30(x,u,P,H,parts,o,c)
% Second-order Taylor with rigorous (real-arithmetic) block remainder.
% Integrate signed affine stage lower polynomials, not norm of travel.
% Fixed plane, all physical constraints, arbitrary finite held input.
b=struct('passed',false,'tubeValid',false,'stageLower',-inf(size(c.offset)),'stageTerminal',-inf(size(c.offset)),'intervalLower',-inf(numel(c.planes)+3,1),'terminalLower',-inf(numel(c.planes)+3,1),'planes',c.planes,'endCenter',x,'endRadius',inf(6,1));
if any(~isfinite(u))||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]),return;end
assert(abs(norm(x(1:4))-1)<1e-10&&abs(norm(x(14:16))-1)<1e-10&&o.geometryMode==1);
G=CBF_COMMON_GEOMETRY(P);pl=c.planes;N=o.substeps;h=H/N;z=x;z(1:4)=z(1:4)/norm(z(1:4));z(14:16)=z(14:16)/norm(z(14:16));r0=blocknorm(z-x);
stStart=c.C*z+c.offset-c.blockNorm*r0;stMin=stStart;g0=gaps(z,r0,u,P,G,pl,o);minTube=g0;ng=numel(pl);angleStart=g0(ng+(1:2));
for k=1:N
 [f,d]=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=r0+h*v+1e-12;
 for it=1:18
  D=variation(z,u,P,r);need=r0+h*(v+D)+1e-12;if all(r>=need),break;end
  r=max(r,need)*1.05+1e-12;if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4,return;end
 D=variation(z,u,P,r);if any(r<r0+h*(v+D)+1e-12),return;end
 D0=variation(z,u,P,r0);[f2,D2]=second28(z,u,P,r,f,d,D);
 dl=c.C*f-c.blockNorm*D0;al=c.C*f2-c.blockNorm*D2;
 % min_{0<=s<=h} dl*s+.5*al*s^2; interior minimum only for al>0.
 qh=h*dl+.5*h^2*al;mn=min(0,qh);idx=al>0&dl<0&dl+h*al>0;mn(idx)=min(mn(idx),-.5*dl(idx).^2./al(idx));
 direct=c.C*z+c.offset-c.blockNorm*r;linear=stStart+min(0,h*(c.C*f-c.blockNorm*D));
 local=max(direct,max(linear,stStart+mn));stMin=min(stMin,local);stEnd=stStart+qh;
 gp=gaps(z,r,u,P,G,pl,o);gp(1:ng)=max(gp(1:ng),geom_stage28(local,c));
 [rate,rateErr]=angle_rate30(z,u,P,o,r);rateLo=rate-rateErr;
 gp(ng+(1:2))=max(gp(ng+(1:2)),angleStart+min(0,h*rateLo));
 angleEnd=angleStart+h*rateLo;minTube=min(minTube,gp);
 % x(h) = x(0)+h*f(x(0))+.5*h^2*x''(xi), componentwise.
 r0=r0+h*D0+.5*h^2*D2;zn=z+h*f+.5*h^2*f2;
 if any(~isfinite(zn))||any(~isfinite(r0))||min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,return;end
 zz=zn;zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));r0=r0+blocknorm(zn-zz);z=zn;
 stStart=max(stEnd,c.C*z+c.offset-c.blockNorm*r0);
 ge=gaps(z,r0,u,P,G,pl,o);angleStart=max(angleEnd,ge(ng+(1:2)));
end
gEnd=gaps(z,r0,u,P,G,pl,o);gEnd(1:numel(pl))=max(gEnd(1:numel(pl)),geom_stage28(stStart,c));
gEnd(ng+(1:2))=max(gEnd(ng+(1:2)),angleStart);
b=struct('passed',all([g0;minTube;gEnd;stMin;stStart]>=o.margin),'tubeValid',true,'stageLower',stMin,'stageTerminal',stStart,'intervalLower',minTube,'terminalLower',gEnd,'planes',pl,'endCenter',z,'endRadius',r0);
end



function [rate,err,energyErr,tensionErr]=angle_rate30(x,u,P,o,r)
% Signed derivative enclosure for the two physical energy functions.
% Unit quaternion and q, exact raw ZOH; no future input assumption.
[f,d]=CBF_COMMON_MODEL(x,u,P);Q=x(1:4);Qd=f(1:4);w=x(5:7);wd=f(5:7);qd=f(14:16);wc=x(17:19);T=u(1);M=P.m+P.mL;L=P.m*P.cableL;cl=L/(2*M*P.gravity);k=o.bodyRatePenalty;
bzd=2*(Q(1)*Qd(1)-Q(2)*Qd(2)-Q(3)*Qd(3)+Q(4)*Qd(4));
rate=[bzd-2*k*dot(w(1:2),wd(1:2));-qd(3)+2*cl*T/L*dot(qd,d.b3)];
D=variation(x,u,P,r);dq=r(6)+norm(wc)*r(5);db=2*r(1);
err=[r(2)+2*norm(w)*r(1)+2*k*(r(2)*(norm(wd(1:2))+D(2))+norm(w(1:2))*D(2));dq+2*cl*T/L*(dq+norm(qd)*db)];
energyErr=[db+k*(2*norm(w(1:2))+r(2))*r(2);r(5)+cl*(2*norm(qd)+dq)*dq];
tensionErr=P.mL/M*(L*(2*norm(qd)+dq)*dq+T*(r(5)+db));
end

function [margin,flag,witness]=joint_lp30(A,b,lpopt)
% Normalized max-min margin. Full physical box, no local search.
S=[20;1;1;1];AS=A.*S';scale=max(1e-8,abs(b)+sum(abs(AS),2));
[z,~,flag]=linprog([zeros(4,1);-1],[-AS./scale,ones(size(A,1),1)],b./scale,[],[],[0;-1;-1;-1;-inf],[1;1;1;1;inf],lpopt);
margin=NaN;witness=nan(4,1);if flag>0&&~isempty(z),witness=S.*z(1:4);margin=min((A*witness+b)./scale);end
end

function [margin,initial,flag]=robust_next30(bb,P,o,c,lpopt)
% A positive margin guarantees ONE common point-row witness for every
% physical state in the certified terminal block ball, not a next-hold
% certificate or controlled invariance. Offline diagnostic only.
margin=NaN;initial=NaN;flag=-9;if isempty(bb)||~bb.tubeValid,return;end
x=bb.endCenter;r=bb.endRadius;[A,b,h]=affine_rows27(x,P,o,c);n=size(c.C,1);err=zeros(size(b));
for j=0:15
 bits=zeros(4,1);for ii=1:4,bits(ii)=double(bitget(uint16(j),ii));end;u=[20*bits(1);2*bits(2:4)-1];D=variation(x,u,P,r);[~,de,eh,et]=angle_rate30(x,u,P,o,r);
 err=max(err,[c.blockNorm*(D+c.lambda*r);de+c.lambda*eh;et]);
end
[~,~,eh]=angle_rate30(x,zeros(4,1),P,o,r);initial=min(h-[c.blockNorm*r;eh]);[margin,flag]=joint_lp30(A,b-err,lpopt);
end

function [u,bb,st,flag,init,point,qpms,certms,candidate]=buffered_candidate30(x,un,P,H,parts,o,c,qopt,buffer)
% One full-box QP; preserve exact early-intervention point rows, and impose
% a small absolute floor on every affine stage. No exponential endpoint
% target, no long-horizon input sequence. Zero-remainder direct rows are
% PROPOSALS; acceptance checks the complete held trajectory and floor.
[A,b,h]=affine_rows27(x,P,o,c);u=[];bb=[];candidate=[];flag=-9;init=min(h);point=NaN;qpms=0;certms=0;st='INITIAL_STAGE';if init<o.margin,return;end
n=size(c.C,1);floor=min(h(1:n),buffer);floor=max(o.margin,floor);
% Shift only affine point rows. Angle and tension remain hard unrelaxed.
b(1:n)=b(1:n)-c.lambda*floor;
[Ad,bd]=direct_rows29(x,P,H,o,c,zeros(6,1),[],false);
% Only geometry-stage Bernstein rows; avoid duplicate angle/tension rows.
bd(n+(1:n))=bd(n+(1:n))+o.margin-floor;
A=[A;Ad(1:2*n,:)];b=[b;bd(1:2*n)];S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);z0=min(hi,max(lo,un./S));AS=A.*S';scale=max(1e-6,abs(b)+sum(abs(AS),2));reserve=1e-5*scale;W=accel_metric28(x,P);tm=tic;
if all(AS*z0+b>=reserve),z=z0;flag=1;else,[z,~,flag]=quadprog(2*W,-2*W*(un./S),-AS./scale,(b-reserve)./scale,[],[],lo,hi,[],qopt);end
qpms=1000*toc(tm);st='BUFFER_QP';if flag<=0||isempty(z)||any(~isfinite(z)),return;end
z=min(hi,max(lo,z));candidate=S.*z;point=min((A*candidate+b)./scale);if point<0,st='BUFFER_RESIDUAL';return;end
tm=tic;bb=directional_tube30(x,candidate,P,H,parts,o,c);certms=1000*toc(tm);st='INTERVAL_REJECT';if bb.passed,st='FLOOR_REJECT';if all(bb.stageTerminal>=floor),u=candidate;st='CERTIFIED';end;end
end

function D=stop_data30()
% Actual REV029 stopped snapshots, unchanged historical 25 ms.
D=[ ...
1 1 1.8500000000000001 0.99983876983066899 0.0059467770601755003 -0.016943144235519701 7.03605765938292e-06 -0.0447905809004146 0.124256493353187 4.37311698588822e-05 -0.15042651893730399 -0.13085638745813 2.95314025630754 0.13169757329303899 -0.19029997335182899 1.0087515250167001 0.014139583810315701 0.0050946777895296003 -0.99988705183530202 -0.011427540418782 0.032172463211364598 2.3279311958177099e-06 0.73283587255211002 -0.54156583934197799 1.6243225732467801 -3.9657999896841699e-05 8.8483218227568905 0.0027338895229037999 -0.0085766133830176006 -3.9657999881148598e-05; ...
1 2 0.42499999999999999 0.99948142385084804 0.012006393150983501 -0.029878579443320199 1.97746243794519e-05 0.22721842175500501 -0.61435172801737203 0.0012642861406554999 -0.72375433579123205 -1.8639773927304399e-06 2.0020477485447601 0.64980753893732301 -8.2036031974189598e-05 0.061606716898783498 0.00065009257942229997 0.00027386736987510002 -0.99999975118812001 0.0077589329852887001 -0.0187460897268063 -8.9917553325441405e-08 8.5897740251533001 -0.28461985468102702 0.84946640263847095 -0.00084578395690719998 10.129472372091 -0.0496446227252463 0.14450493868084399 -0.00063737469064780003; ...
1 3 0.45000000000000001 0.99999913688630004 0.00053387946105759999 -0.0012004996344653 6.6503359506551698e-08 0.085420753676838296 -0.19207998967432899 2.1281073828605401e-05 -0.70750000014838399 -6.5987634008611998e-11 1.99999999929494 0.64999996438916996 -1.58366486499461e-08 -1.6917185953087699e-07 7.2598702737284005e-07 3.2285688474447901e-07 -0.99999999999968403 5.1653966413162001e-05 -0.00011615086966520001 1.58780783061658e-18 8.8486206900538793 -0.058547499487905302 0.153737449105109 -1.38004422367132e-05 NaN NaN NaN NaN; ...
2 1 2.125 0.99982670053484801 0.0059548826511209001 -0.017638260285367101 6.6571295581998498e-06 -0.044434714204962297 0.12770459559771299 4.2622319343903697e-05 0.029937756519201299 -0.12520694407867899 2.95145211724632 0.12867734282403701 -0.18397380438905001 1.0165757051457001 0.0145322735660445 0.0050315903378125998 -0.99988174106924999 -0.011386833939145 0.033386947266599201 2.5131526236468199e-06 0.70817628311603897 -0.52281317154725104 1.6318009551939301 -3.8324038656893497e-05 8.8470990642695106 0.0024950363679205 -0.0078905551150125 -3.83240386399031e-05; ...
2 2 0.69999999999999996 0.99956753337545101 0.010669344036739799 -0.027402756161573401 1.6561732254449499e-05 0.235917909124568 -0.65267583767363502 0.0011751695903749 -0.54500259829721698 -1.0797827862416501e-06 2.00152709311114 0.64987180753901697 -5.2837507953725498e-05 0.050782463710005901 0.00048338804017979999 0.0001969838308521 -0.99999986376667704 0.0061655821028761999 -0.0153914906826162 -5.15061549259386e-08 8.6359313444790509 -0.27133586704798901 0.83654582243735098 -0.00078318765303780002 10.073595483341601 -0.042384039850517197 0.12186441023080299 -0.00062823744042859997; ...
2 3 0.72499999999999998 1 -1.7256192460988699e-30 1.37022075263941e-16 3.4865080928302401e-29 -1.6391928805736099e-29 -1.4970469618490099e-16 1.6208612157279798e-28 -0.52875000000000405 -1.63261755957077e-30 2 0.65000000000000002 -1.0370664064134899e-29 0 -1.66600636292266e-16 4.4750191916633199e-30 -1 6.3510383330296699e-30 6.0304251870008194e-16 1.6405398171725401e-45 8.8486200000000004 4.7345072341683694e-30 3.45593935806418e-17 5.4947028210953395e-30 NaN NaN NaN NaN; ...
3 1 2.3250000000000002 0.99983709821941402 0.0098452892785273003 -0.015127697405015199 8.6270655656091898e-06 -0.063741635348773903 0.094407183577275303 3.13292527024574e-05 0.245592523044627 -0.18138750710356499 2.7427902304774499 0.241295380405666 -0.27619406815700898 0.81152027267582505 0.012651044582477299 0.0083595925151869008 -0.99988502753264197 -0.0203055083142216 0.031087580894872301 2.9939618341434699e-06 2.4207941911965301 -0.78196125004268902 1.27529501670297 -3.4284587179188998e-05 8.8454220068523206 0.0023223181938820002 -0.0032485763125940999 -3.4284587164923303e-05; ...
3 2 0.92500000000000004 0.99962521862113496 0.016343807846241801 -0.021961371400697 2.0197381158333001e-05 0.35333810944486999 -0.5111763927563 0.0014016132956271 -0.39875231173766101 -1.8361129558998901e-06 2.0013184408865499 0.64989045020568104 -8.6301884527705e-05 0.042781158821206901 0.00040508883196200001 0.00031551806806280001 -0.99999986817568498 0.0095643721396550998 -0.0124913616010615 -6.6829950147957003e-08 8.6693079088535097 -0.41112678367210098 0.66247524592426099 -0.00093482799491090003 9.8569841409254693 -0.0610262105867488 0.091718401048389603 -0.00074142414811219999; ...
3 3 0.94999999999999996 1 -1.47402007392284e-30 1.3775644884853099e-16 5.4379681522166297e-29 1.7565823327283801e-29 2.2317040790861098e-16 1.8491018205291699e-28 -0.382500000000005 -5.1433854720471695e-30 2 0.65000000000000002 -2.0891108055450498e-29 0 -3.1019678520366005e-16 4.6271851656278495e-30 -1 -4.8930484936555393e-30 6.42064407960262e-16 4.4887588164689099e-45 8.8486200000000004 7.6840949541054502e-31 5.0366095497160505e-17 4.1254409493224896e-30 NaN NaN NaN NaN; ...
4 1 1.9750000000000001 0.99985845142375696 0.0093771796003942007 -0.0139694503661999 8.7002703672775296e-06 -0.0622263943460451 0.090044204641457196 3.3879350161926099e-05 0.0156490084248113 -0.18908207308476699 2.7445736016944799 0.24685744549316499 -0.28144723079140699 0.79661049268120399 0.011878769646593 0.0081127142890358005 -0.999896533996667 -0.019472845768611802 0.028820285597214002 2.4975519413560902e-06 2.4738299732787601 -0.798821434495119 1.2604558825828001 -3.6045120782718501e-05 8.8481288021991507 0.0029565833125335 -0.0045953373365439998 -3.6045120773708903e-05; ...
4 2 0.57499999999999996 0.999466233229102 0.019718797122978401 -0.026046437623322899 2.7604125543346601e-05 0.30738662166729502 -0.44692685596974302 0.0015596557522913001 -0.62625534382086701 -4.3530534720793997e-06 2.0023068778563302 0.64978000910868305 -0.00017752971319729999 0.062324523778482702 0.0006899768117308 0.00054972569530410003 -0.99999961086675404 0.014150873657853801 -0.018103519456217 -1.8819520410174099e-07 8.5857661089472899 -0.43188995861817903 0.68342214052510697 -0.0010486371191797 9.9482298197836201 -0.079524768970483703 0.12743375428814199 -0.00073372355245210005; ...
4 3 0.625 0.99972306001887001 0.0149876673986283 -0.0181431118507611 2.41831541667525e-05 1.2132460131425 -1.5016500171489 0.0043866760736325002 -0.59375003835917595 -3.2384157172997898e-08 2.0002545541021899 0.64999530199377598 -3.9602096843033401e-06 0.0203247371589938 4.5193670069810597e-05 3.7983118190512097e-05 -0.99999999825740704 0.0030916347064641001 -0.0037000247846662002 -8.1615980491134398e-10 8.7649990343507103 -0.91060456193820605 1.3081069636920799 -0.0028618449385397998 10.5074545383864 -0.43142521524681898 0.551986819446599 -0.0039945947526884001; ...
7 1 1.9750000000000001 0.99920555762627605 -0.0102584004550971 -0.038491835383738703 -0.0011821326728578001 -0.64663771873389397 -0.39165274308561099 -0.0013677095889348999 -0.017037782090596299 0.226875069528541 2.4518272236279501 0.34865815203748501 -0.31065822782909203 0.354065085067921 0.0084460108131022994 0.037106999741207798 -0.99927560536198001 -0.066458104855170605 0.029586185706742499 0.00053693766790589999 5.5103652999744996 0.40988237794145499 1.2121654939939099 0.0028158965774839999 8.7500314953605596 0.062071126367660497 0.185713123861279 0.0028158965774490998; ...
7 2 0.80000000000000004 0.99960957155742702 0.0233875373937825 -0.015287776010946601 -0.0001070050007257 0.22450123792204199 -0.29437169870942897 0.0020048751193748999 -0.56000273611711604 0.25992817523997302 2.0063411604708299 0.54988385566921305 0.24203662058103001 0.11366446595403901 0.00037231288351350001 0.0293434274972184 -0.99956931958010398 0.035072710973643402 -0.010214031919091499 -0.00028678019353100002 8.3629715299561092 -0.271628568009949 0.422719895946635 -0.001114629352791 9.9112867957165705 -0.046040550251356303 0.068607789885307705 7.3004916662400304e-05; ...
7 3 0.84999999999999998 0.9998457582029 0.016767443481684199 -0.0052257944897122002 -6.0948410256456601e-05 0.73160276695729898 -0.83618838620181402 0.00080517439097480003 -0.53250000133550901 0.27196019189437498 2.0013305019884702 0.54999967949162698 0.22742899350756701 0.107225382333463 4.5440290440310496e-06 0.030392057048192402 -0.99953805472714796 0.026016866183320098 -0.00072664373057159998 -2.1976128086157201e-05 8.4107448487895908 -0.49322873603155298 0.67010482093172297 -0.0004182081176277 10.3161756656362 -0.17894544627570899 0.17676152385229599 0.00051097550371729996; ...
8 1 0.92500000000000004 0.94120231897126505 -0.0393020239578366 -0.32584711512194497 0.080107448109627999 0.38656089463676202 -0.097675728286695906 -0.220088948069252 -1.48738919605239 -0.29805112040951998 2.22784584685667 -1.25570489325012 -0.56268790434773597 0.071792344720917306 -0.69439634201985501 -0.052719783312609202 -0.71765893336383402 -0.30287067416385599 1.17137706338315 0.20700298760195801 7.5963550451109203 0.076202450799641705 -1.1868968605779899 0.0104072992746109 7.5963550451132402 0.060142468931038598 -0.999999999995558 0.0104072992745827; ...
8 2 0.92500000000000004 0.94120186514375603 -0.039302966572406499 -0.325848429008809 0.080106973360719702 0.38653862656378002 -0.097675854315110403 -0.22008787653745299 -1.4873918448374499 -0.29804935946071298 2.22785552009117 -1.2557017486795099 -0.56268381919713795 0.071794112690563405 -0.69440129550678997 -0.052718692247315797 -0.71765422055905503 -0.30286523791259501 1.17139239502778 0.207001831997083 7.5963070785745597 0.076209783780091106 -1.1869786896849801 0.010407387374883399 7.5963070785937798 0.060138489007566 -0.99999999996322197 0.010407387374651699; ...
8 3 0.92500000000000004 0.94120186511927695 -0.039302967410159699 -0.32584842896724597 0.080106973406368701 0.38653861469810402 -0.097675852246327396 -0.22008787671205701 -1.48739184540517 -0.29804936004510102 2.2278555217878999 -1.2557017473172001 -0.56268382068866696 0.071794109515757099 -0.69440129626427005 -0.052718691955943399 -0.71765421984752198 -0.302865238156307 1.1713923947367599 0.207001833254778 7.5963070843147698 0.076209794579735701 -1.1869786981067301 0.0104073874124588 7.5963070843339899 0.060138496347403203 -0.99999999996322197 0.010407387412227; ...
9 2 0.94999999999999996 0.98386136457899498 0.011702226132694201 -0.17757970822697799 0.018582798990418099 0.078776134277688703 0.72016525442039303 -0.049737139203607603 -1.2777361431361201 -0.25265032812805199 2.2371006008497099 -0.0086466934817953991 0.158481323616317 -0.23763292913999901 -0.38826329559037198 -0.026169294326032901 -0.921176845850883 -0.10278439778291799 0.20192612494675799 0.0375857740873193 9.2613798519802799 -0.017209964616780302 0.211002487741314 0.0015664864857717999 9.0171844807191608 0.055517077251127998 0.18645735425818999 -0.0023035187439278998; ...
9 3 1.3 0.99649426617563097 0.078848617036523905 0.0220249992929945 0.017232889388103401 0.37355990307262499 0.78153214099282697 -0.052026426332103901 -1.10772892910844 -0.181195738888908 1.9771827341364501 0.86079308110946795 0.249830664899375 -1.40104539525604 -0.27003731600098202 -0.042542629025548201 -0.96190954495866199 0.043650338502752503 -0.65297593834343703 0.016625360398543201 14.4330327010041 -1.0956935014440901 0.26879513718251602 0.0052500605579580998 7.3941339627647897 -0.14562241151897101 -0.047757912780046603 0.0064454868009733001];
end

function r=joint_viability_replay30(P)
D=stop_data30();H=.025;sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=12;
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lpopt=optimoptions('linprog','Display','none');odeopt=odeset('RelTol',1e-11,'AbsTol',1e-13);rows=cell(0,24);bad=false;
for j=1:size(D,1)
 k=D(j,1);x=D(j,4:22)';un=D(j,23:26)';old=D(j,27:30)';parts=sc{k,3};[xr,~]=traj_flat25(0,sc{k,2},sc{k,5},P);x0=traj_initial25(xr,sc{k,4});c=affine_design27(x0,P,G,parts,o,6);
 [A,b]=affine_rows27(x,P,o,c);[mp,~]=joint_lp30(A,b,lpopt);
 [A,b]=direct_rows29(x,P,H,o,c,zeros(6,1),[],true);[md,~]=joint_lp30(A,b,lpopt);
 [A,b]=direct_rows29(x,P,H,o,c,zeros(6,1),[],false);[mn,~]=joint_lp30(A,b,lpopt);
 for m=1:3
  u=[];bb=[];v=[];ms=NaN;oldPass=NaN;st='NO_LOGGED_CANDIDATE';
  if m==1
   if all(isfinite(old)),v=old;t=tic;bo=directional_tube28(x,v,P,H,parts,o,c);bb=directional_tube30(x,v,P,H,parts,o,c);ms=1000*toc(t);oldPass=bo.passed;st='REPLAY';if bb.passed,u=v;end;end
  else
   t=tic;[u,bb,st,~,~,~,~,~,v]=buffered_candidate30(x,un,P,H,parts,o,c,qopt,.002*5^(m-2));ms=1000*toc(t);
  end
  stage=NaN;phys=NaN;el=NaN;np=NaN;ni=NaN;nf=NaN;odeS=NaN;odeG=NaN;T=NaN;corr=NaN;worst='';terminal=NaN;
  if ~isempty(v)&&all(isfinite(v))
   T=v(1);corr=norm((v-un)./[20;1;1;1]);
   if ~isempty(bb)&&bb.tubeValid
    stage=min(bb.stageLower);terminal=min(bb.stageTerminal);phys=min(bb.intervalLower);el=min(bb.intervalLower(end-2:end-1));[~,ix]=min(bb.intervalLower);[~,names]=gaps(x,zeros(6,1),v,P,G,c.planes,o);worst=names{ix};[np,ni,nf]=robust_next30(bb,P,o,c,lpopt);
    [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,v,P),linspace(0,H,33),x,odeopt);odeS=inf;odeG=inf;
    for l=1:size(Y,1),y=Y(l,:)';g=gaps(y,zeros(6,1),v,P,G,c.planes,o);hs=c.C*y+c.offset;odeG=min(odeG,min(g));odeS=min(odeS,min(hs));bad=bad||any(g<bb.intervalLower-1e-7)||any(hs<bb.stageLower-1e-7);end
    bad=bad||any(blocknorm(Y(end,:)'-bb.endCenter)>bb.endRadius+1e-7);
   end
  end
  rows(end+1,:)={sc{k,1},D(j,2),D(j,3),m,st,~isempty(v),~isempty(u),oldPass,mp,md,mn,stage,terminal,phys,el,np,ni,nf,odeS,odeG,T,corr,ms,worst}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Actual REV029 stop snapshots. Replay same candidate with signed energy lower bounds; fixed point+absolute-floor QP proposals, full input box; robust terminal point LP gives a common point witness only, not next-hold or recursive guarantee. Replay timing includes diagnostic old/new enclosure for method 1; LP is offline.','cases',cell2table(rows,'VariableNames',{'Case','OriginalMode','Time','MethodID','Status','Candidate','Accepted','OldTubePassed','CurrentPointMargin','CurrentDecayProposalMargin','CurrentNonnegProposalMargin','StageLower','StageTerminal','PhysicalLower','EnergyLower','RobustNextPointMargin','RobustNextInitial','NextLPFlag','ODEStageMin','ODEPhysicalMin','Thrust','ScaledCorrection','CandidateMs','LimitingPhysical'}));
end

function [E,U,K,t,upper]=cable_upper30(x,P,H,o)
% All measurable bounded actual inputs, not only a constant held input.
% E'= -qdot_z + 2cl*T/(mL)*qdot'*b3. Bound the maximum of E' over
% thrust at each t, without differentiating T (which may jump).
[~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);L=P.m*P.cableL;M=P.m+P.mL;cl=L/(2*M*P.gravity);k=2*cl/L;q=x(14:16);qd=d.pTdot;w=x(5:7);wc=x(17:19);a=20/L;
E=-q(3)-cosd(o.cableDeg)-cl*dot(qd,qd);U=-qd(3)+k*20*max(0,dot(qd,d.b3));
s=norm(wc)+a*H;W=(norm(P.J(:).*w)+sqrt(3)*H)/min(P.J);Qdd=a+s^2;K=Qdd+k*20*(Qdd+s*W);
t=min(H,max(0,-U/K));upper=E+t*U+.5*K*t^2;
end

function r=cable_authority30(P,H)
% Strictly negative upper bound means all bounded inputs leave E>=0 by t.
% Nonnegative upper bound proves NOTHING about existence of a safe input.
o=opts();cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);odeopt=odeset('RelTol',1e-10,'AbsTol',1e-12);rows=cell(0,12);bad=false;D=stop_data30();
for k=1:4*5+size(D,1)
 if k<=20
  ths=[15 25 30 35];es=[0 1e-5 1e-4 1e-3 .01];th=ths(ceil(k/5))*pi/180;Etarget=es(mod(k-1,5)+1);s=sqrt((cos(th)-cosd(o.cableDeg)-Etarget)/cl);x=hover(P);x(1:4)=[cos(th/2);0;-sin(th/2);0];x(14:16)=[sin(th);0;-cos(th)];x(17:19)=[0;-s;0];tag='COUPLED_NEAR_BOUNDARY';
 else,x=D(k-20,4:22)';tag='ACTUAL_STOP_STATE';end
 [E,U,K,t,up]=cable_upper30(x,P,H,o);mx=-inf;excess=-inf;
 for j=0:15
  bits=zeros(4,1);for ii=1:4,bits(ii)=double(bitget(uint16(j),ii));end;u=[20*bits(1);2*bits(2:4)-1];
  if t>0,[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,t,5),x,odeopt);else,Y=x';end
  for l=1:size(Y,1),y=Y(l,:)';[~,a]=CBF_COMMON_MODEL(y,u,P);ee=-y(16)-cosd(o.cableDeg)-cl*dot(a.pTdot,a.pTdot);s=t*(l-1)/max(1,size(Y,1)-1);excess=max(excess,ee-(E+s*U+.5*K*s*s));end
  mx=max(mx,ee);
 end
 bad=bad||excess>1e-8;rows(end+1,:)={tag,k,H,E,U,K,t,up,up<-1e-9,mx,excess,16}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','All-input analytic upper bound on cable-energy function over a finite time; negative upper bound excludes the state from any invariant subset of E>=0. Valid for arbitrary bounded measurable actual inputs, exact model. 16 vertex ODE probes illustrative only. Nonnegative bound does not establish viability.','cases',cell2table(rows,'VariableNames',{'CaseType','CaseID','Dt','InitialEnergy','InitialMaxRate','RateSlopeBound','ProbeTime','AllInputEnergyUpper','Impossible','MaxVertexEndEnergy','MaxODEUpperExcess','VertexCount'}));
end

function [u,bb,st,flag,init,point,qpms,certms,candidate]=point_signed30(x,un,P,H,parts,o,c,qopt,kind)
% Exactly one QP, identical safety rows and full input box for both metrics.
[A,b,h]=affine_rows27(x,P,o,c);init=min(h);u=[];bb=[];st='INITIAL_STAGE';flag=-9;point=NaN;qpms=0;certms=0;candidate=[];
if init<o.margin,return;end
S=[20;1;1;1];lo=[0;-1;-1;-1];hi=ones(4,1);z0=min(hi,max(lo,un./S));AS=A.*S';scale=max(1,abs(b)+sum(abs(AS),2));reserve=1e-5*scale;tm=tic;
if kind==1,W=diag([4 1 1 1]);else,W=accel_metric28(x,P);end
% Box projection of the nominal is valid for these positive diagonal costs.
if all(AS*z0+b>=reserve),z=z0;flag=1;else,[z,~,flag]=quadprog(2*W,-2*W*(un./S),-AS./scale,(b-reserve)./scale,[],[],lo,hi,[],qopt);end
qpms=1000*toc(tm);st='POINT_QP';if flag<=0||isempty(z)||any(~isfinite(z)),return;end
z=min(hi,max(lo,z));v=S.*z;candidate=v;point=min((A*v+b)./scale);if point<0,st='POINT_RESIDUAL';return;end
tm=tic;bb=directional_tube30(x,v,P,H,parts,o,c);certms=1000*toc(tm);st='INTERVAL_REJECT';if bb.passed,u=v;st='CERTIFIED';end
end

function r=buffered_trajectory30(P,H)
% Same fixed stages and acceleration metric; point vs direct discrete proposal.
% A stopped test is not an emergency policy; no joint recursive proof.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));
qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);optODE=odeset('RelTol',1e-10,'AbsTol',1e-12);modes={'POINT_ACCEL_SIGNED','POINT_BUFFER_002','POINT_BUFFER_010'};gains=[6 6 6];
% Warm up both QP paths and the exact directional enclosure before timing.
[xw,uw]=traj_flat25(0,sc{1,2},sc{1,5},P);ow=opts();ow.geometryMode=1;ow.planeMode='CLOSEST';cw=affine_design27(xw,P,G,sc{1,3},ow,6);
zw=quadprog(eye(4),zeros(4,1),[1 0 0 0],.1,[],[],[0;-1;-1;-1],ones(4,1),[],qopt); %#ok<NASGU>
point_signed30(xw,uw,P,H,sc{1,3},ow,cw,qopt,2);buffered_candidate30(xw,uw,P,H,sc{1,3},ow,cw,qopt,.002);
rows=cell(0,79);summary=cell(0,17);bad=false;lpopt=optimoptions('linprog','Display','none');
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,~]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});
 for j=1:numel(modes)
  x=x0;o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=max(4,ceil(H/(.025/12)));lam=gains(j);tm=tic;c=[];
  if lam>0,c=affine_design27(x,P,G,parts,o,lam);o.fixedPlanes=c.planes;h0=c.C*x+c.offset;gg=gaps(x,zeros(6,1),[P.gravity*(P.m+P.mL);0;0;0],P,G,c.planes,o);bad=bad||abs(min(h0(c.base))-min(gg(1:numel(c.planes))))>1e-9;end
  setup=1000*toc(tm);tt=zeros(0,1);done=0;inter=0;miss=0;first=NaN;last='COMPLETE';minPhys=inf;maxErr=0;
  for step=1:N
   t=(step-1)*H;xstart=x;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nom=min([20;1;1;1],max([0;-1;-1;-1],un));nomms=1000*toc(tm);
   tm=tic;planems=0;qpms=0;certms=0;ini=NaN;point=NaN;flag=NaN;nev=1;of=o;candidate=[];
   if j==1
    [u,bb,st,flag,ini,point,qpms,certms,candidate]=point_signed30(x,un,P,H,parts,o,c,qopt,2);
   else
    [u,bb,st,flag,ini,point,qpms,certms,candidate]=buffered_candidate30(x,un,P,H,parts,o,c,qopt,.002*5^(j-2));
   end
   cbfms=1000*toc(tm);total=nomms+cbfms;tt(end+1,1)=total;onTime=total<1000*H;miss=miss+~onTime;cert=~isempty(u);apply=cert&&onTime;if ~onTime,st='DEADLINE';end
   tube=NaN;stage=NaN;terminal=NaN;if ~isempty(bb)&&isfield(bb,'intervalLower'),tube=min(bb.intervalLower);if isfield(bb,'stageLower'),stage=min(bb.stageLower);terminal=min(bb.stageTerminal);end;end
   corr=NaN;phys=nan(1,9);actualStage=NaN;nextStage=NaN;err=norm(x(8:10)-p);uu=nan(4,1);if cert,uu=u;end
   limitInit='';limitTube='';lpMargin=NaN;lpFlag=NaN;rejectedODEStage=NaN;rejectedODEPhysical=NaN;
   if ~apply&&lam>0
    % OFFLINE diagnosis only. The LP ranges over the full physical input box.
    [AA,dd,hh]=affine_rows27(x,P,o,c);labels=[c.labels;{'BODY_ENERGY';'CABLE_ENERGY'}];[~,ix]=min(hh);limitInit=labels{ix};
    if ~isempty(bb)&&isfield(bb,'stageLower'),[~,ix]=min(bb.stageLower);limitTube=c.labels{ix};end
    SS=[20;1;1;1];AA=AA.*SS';ss=max(1,abs(dd)+sum(abs(AA),2));
    [vv,~,lpFlag]=linprog([zeros(4,1);-1],[-AA./ss,ones(size(AA,1),1)],dd./ss,[],[],[0;-1;-1;-1;-inf],[1;1;1;1;inf],lpopt);if lpFlag>0&&~isempty(vv),lpMargin=vv(5);end
    if ~isempty(candidate)
     [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,candidate,P),linspace(0,H,33),x,optODE);rejectedODEStage=inf;rejectedODEPhysical=inf;
     for ll=1:size(Y,1),yy=Y(ll,:)';rejectedODEStage=min(rejectedODEStage,min(c.C*yy+c.offset));rejectedODEPhysical=min(rejectedODEPhysical,min(gaps(yy,zeros(6,1),candidate,P,G,c.planes,o)));end
    end
   end
   if apply
    [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,optODE);phys=inf(1,9);actualStage=inf;
    for l=1:size(X,1)
     xx=X(l,:)';gv=gaps(xx,zeros(6,1),u,P,G,bb.planes,of);phys=min(phys,group_min16(gv,bb.planes));bad=bad||any(gv<bb.intervalLower-1e-7);
     if lam>0,hs=c.C*xx+c.offset;actualStage=min(actualStage,min(hs));bad=bad||any(hs<bb.stageLower-1e-7);end
    end
    xn=traj_normalize25(X(end,:)');if dot(xn(1:4),X(end,1:4)')<0,xn(1:4)=-xn(1:4);end; if lam>0,nextStage=min(c.C*xn+c.offset);bad=bad||nextStage< -1e-7||any(c.C*xn+c.offset<bb.stageTerminal-1e-7);else,actualStage=NaN;end
    [xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);err=norm(xn(8:10)-xrn(8:10));maxErr=max(maxErr,err);corr=norm((u-nom)./[20;1;1;1]);if corr>1e-6,inter=inter+1;if isnan(first),first=t;end;end
    minPhys=min(minPhys,min(phys));bad=bad||min(phys)<-1e-7;done=done+1;x=xn;
   end
   candLog=nan(4,1);if ~isempty(candidate),candLog=candidate;elseif cert,candLog=u;end
   rows(end+1,:)=[{sc{k,1},modes{j},H,lam,step,t,st,cert,onTime,apply,nev,ini,point,tube,stage,terminal,actualStage,nextStage,nomms,planems,qpms,certms,cbfms,total,corr,err},num2cell(uu'),num2cell(x(8:10)'),{flag},num2cell(phys),{limitInit,limitTube,lpMargin,lpFlag,rejectedODEStage,rejectedODEPhysical},num2cell(xstart'),num2cell(un'),num2cell(p'),num2cell(candLog')]; %#ok<AGROW>
   if ~apply,last=st;break;end
  end
  v=sort(tt);if ~isfinite(minPhys),minPhys=NaN;end
  summary(end+1,:)={sc{k,1},modes{j},H,lam,N,done,inter,first,miss,done==N&&strcmp(last,'COMPLETE'),last,median(v),v(max(1,ceil(.95*numel(v)))),max(v),setup,minPhys,maxErr}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV030: fixed lambda=6 and planes, same acceleration metric. Signed physical energy enclosure; compare original point proposals and point plus absolute terminal buffer (0.002, 0.010) direct rows. Full-box one QP; exact-model final certificate only. No recursive guarantee, HLC or reference correction. Warm-up excluded, measured deadline includes research nominal controller.','cases',cell2table(rows,'VariableNames',{'Case','Method','Dt','Lambda','Step','Time','Status','Certified','OnTime','Applied','Candidates','InitialStage','PointNormalized','PhysicalTubeLower','StageTubeLower','StageTerminalLower','ODEStageMin','NextStage','NominalMs','PlaneMs','QPms','CertMs','CBFMs','TotalMs','ScaledCorrection','TrackingError','Thrust','TauX','TauY','TauZ','LoadX','LoadY','LoadZ','QPFlag','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','LimitingInitialStage','LimitingTubeStage','OfflineJointPointMargin','OfflineLPFlag','RejectedCandidateODEStageMin','RejectedCandidateODEPhysicalMin','StartQ0','StartQ1','StartQ2','StartQ3','StartWx','StartWy','StartWz','StartLoadX','StartLoadY','StartLoadZ','StartVx','StartVy','StartVz','StartCableX','StartCableY','StartCableZ','StartCableWx','StartCableWy','StartCableWz','NominalThrust','NominalTauX','NominalTauY','NominalTauZ','ReferenceX','ReferenceY','ReferenceZ','ProposedThrust','ProposedTauX','ProposedTauY','ProposedTauZ'}),'planCases',cell2table(summary,'VariableNames',{'Case','Method','Dt','Lambda','PlannedSteps','AppliedSteps','Interventions','FirstInterventionTime','DeadlineMisses','Completed','StopReason','MedianMs','P95Ms','MaxMs','OfflineSetupMs','MinSampledPhysicalGap','MaxTrackingError'}));
end




function M=plane_maps31(P,lam)
% h_i(n,x)=n'*V_i(x)-rho(n)-radius. Same affine stages as REV030;
% vertical-only higher rows are duplicates, so fixed row count is harmless.
[A,~]=hover_linear(P);E=zeros(16,19);E(:,[2:4,5:7,8:10,11:13,14:15,17:18])=eye(16);F=eye(16)+A/lam;
M=cell(3,1);
for b=1:3
 if b==1,ends=P.cableL;elseif b==2,ends=[0 P.cableL];else,ends=0;end
 T=zeros(3,19,0);base=false(0,1);labels=cell(0,1);
 for s=ends
  Lh=zeros(3,16);Lh(1:2,7:8)=eye(2);Lh(1:2,13:14)=-s*eye(2);Lv=zeros(3,16);Lv(3,9)=1;
  order=6;if s>0,order=4;end
  for i=0:order-1
   Q=(Lh*F^i+Lv*F^min(i,1))*E;Q(3,16)=Q(3,16)-s;
   T(:,:,end+1)=Q;base(end+1,1)=i==0;labels{end+1,1}=sprintf('L%.3g_STAGE%d',s,i); %#ok<AGROW>
  end
 end
 % Row stack is [V1;V2;...] in MATLAB column-major ordering.
 M{b}=struct('T',T,'stack',reshape(permute(T,[1 3 2]),[],19),'base',base,'labels',{labels});
end
end

function c=plane_design31(pl,M,G,lam)
C=zeros(0,19);off=zeros(0,1);base=false(0,1);labels=cell(0,1);R=[G.droneSafetyRadius,G.cableSafetyRadius,G.loadSafetyRadius];
for j=1:numel(pl)
 p=pl(j);m=M{p.body};n=p.n;N=numel(m.base);a=reshape(n'*reshape(permute(m.T,[1 3 2]),3,[]),N,19);
 C=[C;a];off=[off;repmat(-n'*p.c-p.support-R(p.body),N,1)];base=[base;m.base]; %#ok<AGROW>
 for k=1:N,labels{end+1,1}=[p.name '_' m.labels{k}];end %#ok<AGROW>
end
c=struct('C',C,'offset',off,'base',base,'labels',{labels},'planes',pl,'lambda',lam,'blockNorm',[vecnorm(C(:,1:4),2,2),vecnorm(C(:,5:7),2,2),vecnorm(C(:,8:10),2,2),vecnorm(C(:,11:13),2,2),vecnorm(C(:,14:16),2,2),vecnorm(C(:,17:19),2,2)]);
end

function [D,S,r,rb]=plane_cloud31(x,f,M,G,lam)
R=[G.droneSafetyRadius,G.cableSafetyRadius,G.loadSafetyRadius];D=cell(3,1);S=D;r=D;rb=D;
for b=1:3
 m=M{b};V=reshape(m.stack*x,3,[]);dV=reshape(m.stack*f,3,[]);D{b}=V;S{b}=V+dV/lam;r{b}=R(b)*ones(1,size(V,2));rb{b}=m.base;
end
end

function ax=plane_axes31(a)
if strcmp(char(a.kind),'sphere'),ax=repmat(a.params.radius,3,1);else,ax=a.params.axes(:);end
end

function [v,idx]=plane_score31(n,V,r,A)
% V already relative to obstacle center; columns are virtual points.
[v,idx]=min(V'*n-r(:),[],1);v=v-norm(A*n);
end

function [n,best,found]=plane_bank31(V,r,Vgate,rg,A,old,margin,extra)
% Finite deterministic bank + bounded tangent supergradient search.
% No nonlinear solver, no restriction on physical input box. Gate is on
% new stages at the exact current state. Old unit normal is always tried.
% For shared planes old may be just one of several former body normals.
[aa,bb,cc]=ndgrid(-1:1,-1:1,-1:1);N=[old,extra,V,(A'*A)\V,[aa(:)';bb(:)';cc(:)']];
len=vecnorm(N);N=N(:,len>1e-12);N=N./vecnorm(N);rho=vecnorm(A*N);
score=min(V'*N-r(:),[],1)-rho;gate=min(Vgate'*N-rg(:),[],1)-rho;
valid=gate>=margin;score(~valid)=-inf;[best,ix]=max(score);n=N(:,ix);found=isfinite(best);if ~found,return;end
% Deterministic refinement: bounded 4 iterations, 3 step sizes each.
for it=1:4
 [~,k]=plane_score31(n,V,r,A);g=V(:,k)-A'*(A*n)/norm(A*n);g=g-n*(n'*g);if norm(g)<1e-12,break;end
 Ns=n+g/norm(g)*[.25 .08 .025];Ns=Ns./vecnorm(Ns);rh=vecnorm(A*Ns);val=min(V'*Ns-r(:),[],1)-rh;ok=min(Vgate'*Ns-rg(:),[],1)-rh>=margin;val(~ok)=-inf;[q,j]=max(val);
 if q<=best+1e-12,break;end;n=Ns(:,j);best=q;
end
end

function [pl,changed,maxangle,selectOK,c]=plane_select31(x,un,P,G,parts,o,M,old,mode,lam)
% 1 fixed; 2 geometry renewal; 3 stage aware; 4 nominal-control aware;
% 5 shared nominal-control aware (if common valid, else old per-body).
% No change of CBF method during flight; a fixed normal selection rule.
pl=old;changed=0;maxangle=0;selectOK=true;if mode==1,c=plane_design31(pl,M,G,lam);selectOK=all(c.C*x+c.offset>=o.margin);return;end
nom=min([20;1;1;1],max([0;-1;-1;-1],un));f=CBF_COMMON_MODEL(x,nom,P);[D,S,r,base]=plane_cloud31(x,f,M,G,lam);
for j=1:numel(parts)
 a=parts(j);ctr=a.center(:);A=diag(plane_axes31(a))*a.R';ids=3*(j-1)+(1:3);oldN=[old(ids).n];
 if mode==5
  V=cat(2,D{:})-ctr;W=cat(2,S{:})-ctr;rr=cat(2,r{:});[n,~,ok]=plane_bank31([V W],[rr rr],V,rr,A,oldN, o.margin,zeros(3,0));
  if ok,for b=1:3,pl(ids(b)).n=n;pl(ids(b)).support=norm(A*n);end;end
 else
  for b=1:3
   V=D{b}-ctr;W=S{b}-ctr;rr=r{b};ex=oldN;
   if mode==2, % geometry score, but all current stages must stay valid
    [nc,~]=closest_plane27(x,P,G,a,b,oldN(:,b));ex=[ex,nc];O=V(:,base{b});rrO=rr(base{b});
   elseif mode==3,O=V;rrO=rr;
   else,O=[V W];rrO=[rr rr];end
   [n,~,ok]=plane_bank31(O,rrO,V,rr,A,oldN(:,b),o.margin,ex);
   if ok,pl(ids(b)).n=n;pl(ids(b)).support=norm(A*n);end
  end
 end
end
c=plane_design31(pl,M,G,lam);selectOK=all(c.C*x+c.offset>=o.margin);
for k=1:numel(pl),angle=acosd(max(-1,min(1,dot(pl(k).n,old(k).n))));maxangle=max(maxangle,angle);changed=changed+(norm(pl(k).n-old(k).n)>1e-8);end
end

function [score,flag,ms,n,upper]=plane_soc31(V,r,A,sopt)
% Offline convex oracle on unit ball. If positive optimum, unit sphere
% has same optimum: normalization improves each positive separation.
% Report re-evaluated unit-normal score, not a solver-certified upper bound.
% Variables [n(3); support; t]. ||An||<=support, ||n||<=1.
tm=tic;ss(1)=secondordercone([A zeros(3,2)],zeros(3,1),[0;0;0;1;0],0);ss(2)=secondordercone([eye(3) zeros(3,2)],zeros(3,1),zeros(5,1),-1);
[y,~,flag]=coneprog([0;0;0;0;-1],ss,[-V' ones(size(V,2),2)],-r(:),[],[],[-ones(3,1);0;-inf],[ones(3,1);inf;inf],sopt);ms=1000*toc(tm);score=NaN;n=nan(3,1);upper=NaN;
if flag>0&&~isempty(y)&&norm(y(1:3))>1e-10
 n=y(1:3)/norm(y(1:3));score=plane_score31(n,V,r,A);
 % Support point yE belongs to the ellipsoid; for any convex weights w,
 % max_unit min_i gap <= ||V*w-yE|| - r*w. No solver dual needed.
 yE=A'*(A*n)/norm(A*n);upper=min(vecnorm(V-yE)-r);g=V'*n-r(:)-norm(A*n);[~,ord]=sort(g);K=min(6,numel(ord));
 for i=1:K
  for j=i+1:K
   for a=[.25 .5 .75],w=a*V(:,ord(i))+(1-a)*V(:,ord(j));rr=a*r(ord(i))+(1-a)*r(ord(j));upper=min(upper,norm(w-yE)-rr);end
  end
 end
end
end

function [c,old,err]=initial_plane31(x,P,G,parts,o,lam,M)
% Original initial common-plane policy. New row construction must agree
% with old stage values, except duplicated vertical rows.
a=affine_design27(x,P,G,parts,o,lam);old=a.planes;c=plane_design31(old,M,G,lam);h=c.C*x+c.offset;ho=a.C*x+a.offset;err=abs(min(h)-min(ho));
% Stronger correspondence by stage name, coefficient and offset.
for k=1:numel(a.labels),ix=find(strcmp(c.labels,a.labels{k}),1);if isempty(ix),err=inf;else,err=max([err,norm(c.C(ix,:)-a.C(k,:)),abs(c.offset(ix)-a.offset(k))]);end;end
end

function r=plane_support_replay31(P)
% Actual REV030 stopped states, original recorded H. No reading old ZIP at
% runtime; snapshot matrix embedded below. All candidate timings exclude
% offline LP and SOCP. Compare geometry, stage, control, common planes.
H=.025;lam=6;sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);M=plane_maps31(P,lam);D=plane_data31();modes={'FIXED','RENEW_GEOMETRY','RENEW_STAGE','RENEW_CONTROL','RENEW_SHARED_CONTROL'};
o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=12;qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lpopt=optimoptions('linprog','Display','none');sopt=optimoptions('coneprog','Display','none');rows=cell(0,28);oracle=cell(0,16);bad=false;
for k=1:size(D,1)
 id=D(k,1);parts=sc{id,3};x=D(k,4:22)';un=D(k,23:26)';prev=D(k,27:30)';[xr,~]=traj_flat25(0,sc{id,2},sc{id,5},P);x0=traj_initial25(xr,sc{id,4});[~,old,err]=initial_plane31(x0,P,G,parts,o,lam,M);bad=bad||err>1e-10;
 nom=min([20;1;1;1],max([0;-1;-1;-1],un));f=CBF_COMMON_MODEL(x,nom,P);[V,W,rr,base]=plane_cloud31(x,f,M,G,lam);
 % SOCP diagnostic per obstacle: both individual part planes and shared.
 for j=1:numel(parts)
  a=parts(j);A=diag(plane_axes31(a))*a.R';ctr=a.center(:);
  for b=0:3
   if b==0,v=cat(2,V{:})-ctr;w=cat(2,W{:})-ctr;r0=cat(2,rr{:});ib=cat(1,base{:});else,v=V{b}-ctr;w=W{b}-ctr;r0=rr{b};ib=base{b};end
   [gg,fg,tg,~,ug]=plane_soc31(v(:,ib),r0(ib),A,sopt);[gs,fs,ts,~,us]=plane_soc31(v,r0,A,sopt);[gc,fc,tc,~,uc]=plane_soc31([v w],[r0 r0],A,sopt);
   oracle(end+1,:)={sc{id,1},k,D(k,2),D(k,3),j,b,gg,gs,gc,fg,fs,fc,tg+ts+tc,ug,us,uc}; %#ok<AGROW>
   % Ordered nested clouds; check only if positive optima and solver success.
   if min([gg gs gc])>0,bad=bad||gs>gg+1e-5||gc>gs+1e-5;end
   bad=bad||any([gg gs gc]>[ug us uc]+1e-9);
  end
 end
 for mode=1:5
  tm=tic;[pl,changed,angle,ok,c]=plane_select31(x,un,P,G,parts,o,M,old,mode,lam);pms=1000*toc(tm);
  [A,b,h]=affine_rows27(x,P,o,c);[mu,lf]=joint_lp30(A,b,lpopt);[u,bb,st,flag,ini,point,qms,cms,cand]=point_signed30(x,un,P,H,parts,o,c,qopt,2); %#ok<ASGLU>
  hg=gaps(x,zeros(6,1),nom,P,G,pl,o);g0=min(hg(1:numel(pl)));baseerr=max(abs(geom_stage28(c.C*x+c.offset,c)-hg(1:numel(pl))));bad=bad||baseerr>1e-9;
  oldbb=[];if all(isfinite(prev))&&all(prev>=[0;-1;-1;-1])&&all(prev<=[20;1;1;1]),oldbb=directional_tube30(x,prev,P,H,parts,o,c);end
  oldok=~isempty(oldbb)&&oldbb.passed;stage=NaN;phys=NaN;nextmu=NaN;nextinit=NaN;odestage=NaN;odephys=NaN;cor=NaN;T=NaN;
  if ~isempty(bb)&&bb.tubeValid,stage=min(bb.stageLower);phys=min(bb.intervalLower);[nextmu,nextinit]=robust_next30(bb,P,o,c,lpopt);end
  if ~isempty(cand)
   cor=norm((cand-nom)./[20;1;1;1]);T=cand(1);[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,cand,P),linspace(0,H,33),x,odeset('RelTol',1e-11,'AbsTol',1e-13));odestage=inf;odephys=inf;
   for jj=1:size(Y,1),xx=Y(jj,:)';odestage=min(odestage,min(c.C*xx+c.offset));odephys=min(odephys,min(gaps(xx,zeros(6,1),cand,P,G,pl,o)));end
   if ~isempty(u),bad=bad||min(odestage,odephys)<-1e-7;end
  end
  rows(end+1,:)={sc{id,1},k,D(k,2),D(k,3),modes{mode},st,changed,angle,ok,g0,min(h),min((A*nom+b)),mu,lf,~isempty(cand),~isempty(u),oldok,stage,phys,nextmu,nextinit,odestage,odephys,cor,T,pms,qms,cms}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV031 actual REV030 stop snapshots; same fixed lambda and full-box joint point QP. Compare old planes, gated geometry, stage and nominal-control aware plane banks and common plane rule. Fixed within each hold; new stage membership checked. Offline SOCP scores are numerical benchmarks; explicit primal convex-combination upper bounds in real arithmetic; robust next-point LP not recursive certificate. No HLC.','cases',cell2table(rows,'VariableNames',{'Case','Snapshot','OriginalMode','Time','PlaneMethod','Status','ChangedPlanes','MaxAngleDeg','NewStageGate','GeometryMin','InitialMin','NominalPointMin','JointPointMargin','LPFlag','Candidate','Accepted','OriginalInputAccepted','StageLower','PhysicalLower','NextPointMargin','NextInitial','ODEStageMin','ODEPhysicalMin','ScaledCorrection','Thrust','PlaneMs','QPms','CertMs'}),'planCases',cell2table(oracle,'VariableNames',{'Case','Snapshot','OriginalMode','Time','Obstacle','Body0Shared','GeometrySOC','StageSOC','ControlSOC','GeometryFlag','StageFlag','ControlFlag','OfflineSOCms','GeometryUpper','StageUpper','ControlUpper'}));
end

function r=plane_trajectory31(P,H)
% Same model, nominal controller, weights, point conditions, tube and
% stopping rule. Only the separating-plane policy varies across runs.
sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);lam=6;M=plane_maps31(P,lam);[A,B]=hover_linear(P);F=expm([A B;zeros(4,20)]*H);[K,~]=riccati(F(1:16,1:16),F(1:16,17:20));qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lpopt=optimoptions('linprog','Display','none');ode=odeset('RelTol',1e-10,'AbsTol',1e-12);
o=opts();o.margin=1e-7;o.geometryMode=1;o.planeMode='CLOSEST';o.substeps=max(4,ceil(H/(.025/12)));modes={'FIXED','RENEW_GEOMETRY','RENEW_STAGE','RENEW_CONTROL','RENEW_SHARED_CONTROL'};rows=cell(0,91);plans=cell(0,19);bad=false;
% Warm up each path outside measured time, do not reuse its result.
[xw,uw]=traj_flat25(0,sc{1,2},sc{1,5},P);[~,pw]=initial_plane31(xw,P,G,sc{1,3},o,lam,M);zw=quadprog(eye(4),zeros(4,1),[1 0 0 0],.1,[],[],[0;-1;-1;-1],ones(4,1),[],qopt); %#ok<NASGU>
for j=1:5,[pl,~,~,~,c]=plane_select31(xw,uw,P,G,sc{1,3},o,M,pw,j,lam);point_signed30(xw,uw,P,H,sc{1,3},o,c,qopt,2);end
for k=1:size(sc,1)
 parts=sc{k,3};dur=sc{k,5};N=floor(dur/H+1e-10);[xr,~]=traj_flat25(0,sc{k,2},dur,P);x0=traj_initial25(xr,sc{k,4});[c0,p0,err]=initial_plane31(x0,P,G,parts,o,lam,M);bad=bad||err>1e-10;
 for j=1:5
  x=x0;old=p0;c=c0;lastBB=[];done=0;inter=0;miss=0;renew=0;last='COMPLETE';tt=zeros(0,1);pTime=tt;minphys=inf;maxerr=0;maxz=x(10);minz=x(10);first=NaN;
  for step=1:N
   xstart=x;t=(step-1)*H;tm=tic;[xr,ur]=traj_flat25(t,sc{k,2},dur,P);p=xr(8:10);un=ur+K*(chart(x,p)-chart(xr,p));nom=min([20;1;1;1],max([0;-1;-1;-1],un));nms=1000*toc(tm);
   tm=tic;oldStage=min(c.C*x+c.offset);[pl,changed,angle,gate,c]=plane_select31(x,un,P,G,parts,o,M,old,j,lam);
   % Diagnostic: membership under the entire previous certified endpoint
   % ball, not only the new exact measured state. Not enforced online.
   if isempty(lastBB),renewLower=min(c.C*x+c.offset);else,renewLower=min(c.C*lastBB.endCenter+c.offset-c.blockNorm*lastBB.endRadius);end
   robustRenew=renewLower>=o.margin;pms=1000*toc(tm);
   tm=tic;[u,bb,st,flag,ini,point,qms,cms,cand]=point_signed30(x,un,P,H,parts,o,c,qopt,2);cbfms=pms+1000*toc(tm);total=nms+cbfms;tt(end+1,1)=total;pTime(end+1,1)=pms;on=total<1000*H;miss=miss+~on;cert=~isempty(u);apply=cert&&on;if ~on,st='DEADLINE';end
   % Explicit plane-transition gate on ALL new stages, not only distance.
   bad=bad||(cert&&~gate);if cert&&~gate,apply=false;st='PLANE_GATE';end
   sg=NaN;pg=NaN;terminal=NaN;nextStage=NaN;minODE=NaN;corr=NaN;mu=NaN;lf=NaN;phys=nan(1,9);uu=nan(4,1);pc=nan(4,1);if ~isempty(cand),pc=cand;end
   if ~isempty(bb)&&bb.tubeValid,sg=min(bb.stageLower);pg=min(bb.intervalLower);terminal=min(bb.stageTerminal);end
   if apply
    uu=u;[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,ode);phys=inf(1,9);minODE=inf;
    for z=1:size(Y,1),xx=Y(z,:)';gv=gaps(xx,zeros(6,1),u,P,G,pl,o);hs=c.C*xx+c.offset;minODE=min(minODE,min(hs));phys=min(phys,group_min16(gv,pl));bad=bad||any(gv<bb.intervalLower-1e-7)||any(hs<bb.stageLower-1e-7);end
    xn=traj_normalize25(Y(end,:)');if dot(xn(1:4),Y(end,1:4)')<0,xn(1:4)=-xn(1:4);end;nextStage=min(c.C*xn+c.offset);bad=bad||nextStage< -1e-7||any(c.C*xn+c.offset<bb.stageTerminal-1e-7)||min(phys)<-1e-7;
    [xrn,~]=traj_flat25(t+H,sc{k,2},dur,P);maxerr=max(maxerr,norm(xn(8:10)-xrn(8:10)));maxz=max(maxz,max(Y(:,10)));minz=min(minz,min(Y(:,10)));corr=norm((u-nom)./[20;1;1;1]);if corr>1e-6,inter=inter+1;if isnan(first),first=t;end;end
    minphys=min(minphys,min(phys));done=done+1;renew=renew+(changed>0);old=pl;lastBB=bb;x=xn;
   else
    % Only failed cycle gets offline full-domain feasibility diagnostics.
    [AA,b]=affine_rows27(x,P,o,c);[mu,lf]=joint_lp30(AA,b,lpopt);last=st;
   end
   normals=nan(3,6);no=3*numel(parts);normals(:,1:no)=[pl(1:no).n];
   rows(end+1,:)=[{sc{k,1},modes{j},H,step,t,st,cert,on,apply,changed,angle,gate,ini,point,sg,pg,terminal,nextStage,minODE,nms,pms,qms,cms,total,corr,mu,lf},num2cell(uu'),num2cell(pc'),num2cell(x(8:10)'),num2cell(phys),num2cell(xstart'),num2cell(un'),num2cell(normals(:)'),{oldStage,renewLower,robustRenew}]; %#ok<AGROW>
   if ~apply,break;end
  end
  v=sort(tt);if ~isfinite(minphys),minphys=NaN;end
  plans(end+1,:)={sc{k,1},modes{j},H,N,done,inter,first,renew,miss,done==N&&strcmp(last,'COMPLETE'),last,median(v),v(max(1,ceil(.95*numel(v)))),max(v),median(pTime),minphys,maxerr,minz,maxz}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV031 five fixed separating-plane policies, nine active trajectories. One full-box QP and same signed interval verifier, all physical constraints. New planes checked for stage membership at sample, fixed for hold; only conditional one-hold certificate, no joint recursive feasibility or deadline fallback. Research nominal controller, no production HLC/trajectory edit.','cases',cell2table(rows,'VariableNames',{'Case','PlaneMethod','Dt','Step','Time','Status','Certified','OnTime','Applied','ChangedPlanes','MaxAngleDeg','StageGate','InitialMin','PointMargin','StageLower','PhysicalLower','StageTerminal','NextStage','ODEStageMin','NominalMs','PlaneMs','QPms','CertMs','TotalMs','ScaledCorrection','OfflineJointPointMargin','OfflineLPFlag','Thrust','TauX','TauY','TauZ','CandidateThrust','CandidateTauX','CandidateTauY','CandidateTauZ','LoadX','LoadY','LoadZ','ObsBody','ObsCable','ObsLoad','GroundBody','GroundCable','GroundLoad','BodyEnergy','CableEnergy','Tension','StartQ0','StartQ1','StartQ2','StartQ3','StartWx','StartWy','StartWz','StartLoadX','StartLoadY','StartLoadZ','StartVx','StartVy','StartVz','StartCableX','StartCableY','StartCableZ','StartCableWx','StartCableWy','StartCableWz','NominalThrust','NominalTauX','NominalTauY','NominalTauZ','Obs1BodyNx','Obs1BodyNy','Obs1BodyNz','Obs1CableNx','Obs1CableNy','Obs1CableNz','Obs1LoadNx','Obs1LoadNy','Obs1LoadNz','Obs2BodyNx','Obs2BodyNy','Obs2BodyNz','Obs2CableNx','Obs2CableNy','Obs2CableNz','Obs2LoadNx','Obs2LoadNy','Obs2LoadNz','OldStageAtStart','PrevEndpointBallNewStageLower','PrevEndpointBallNewStagePass'}),'planCases',cell2table(plans,'VariableNames',{'Case','PlaneMethod','Dt','PlannedSteps','AppliedSteps','Interventions','FirstIntervention','RenewedSteps','DeadlineMisses','Completed','StopReason','MedianMs','P95Ms','MaxMs','MedianPlaneMs','MinSampledPhysicalGap','MaxTrackingError','MinLoadZ','MaxLoadZ'}));
end

function D=plane_data31()
% REV030 actual stopped states (case,mode,t,x19,nom4,candidate4).
D=[ ...
1 1 1.8500000000000001 0.99983876983066899 0.0059467770601755003 -0.016943144235519701 7.03605765938292e-06 -0.0447905809004146 0.124256493353187 4.37311698588822e-05 -0.15042651893730399 -0.13085638745813 2.95314025630754 0.13169757329303899 -0.19029997335182899 1.0087515250167001 0.014139583810315701 0.0050946777895296003 -0.99988705183530202 -0.011427540418782 0.032172463211364598 2.3279311958177099e-06 0.73283587255211002 -0.54156583934197799 1.6243225732467801 -3.9657999896841699e-05 8.8483218227568905 0.0027338895229037999 -0.0085766133830176006 -3.9657999881148598e-05; ...
1 2 1.825 0.99981142455784899 0.0064450469230347999 -0.018318751194925102 6.9586547170763998e-06 -0.046999872906991098 0.12898078061563301 4.0936675473157303e-05 -0.15543180682796301 -0.126727918657043 2.93119436603439 0.13478185910652099 -0.189188983955736 1.00885441449333 0.014861561327170401 0.0053508035266829996 -0.99987524366619696 -0.0123239657420918 0.034770664638289497 2.89798384346735e-06 0.82495021523730305 -0.53653958518510003 1.6099444589609 -3.77333542681868e-05 8.8448747266039707 0.0022713911219124998 -0.0064884699586058997 -3.7733338991041698e-05; ...
1 3 1.825 0.99982803697650202 0.0061468535351231002 -0.017496074434376702 6.8350723024041301e-06 -0.045700981423442401 0.12623175121675501 4.3143719952672101e-05 -0.16213017346227401 -0.12918679524076801 2.9442498001532398 0.13293802425562601 -0.18985319540946 1.0086214139083001 0.014431985736654 0.0051985311808646004 -0.99988233960864503 -0.011787945713766099 0.033216854059651899 2.5556878570403601e-06 0.77084985602751399 -0.539522573846697 1.6184665152606501 -3.8950904081504103e-05 8.8467089816844098 0.0026030735121364999 -0.0079223511174532999 0.00017594342196209999; ...
2 1 2.125 0.99982670053484801 0.0059548826511209001 -0.017638260285367101 6.6571295581998498e-06 -0.044434714204962297 0.12770459559771299 4.2622319343903697e-05 0.029937756519201299 -0.12520694407867899 2.95145211724632 0.12867734282403701 -0.18397380438905001 1.0165757051457001 0.0145322735660445 0.0050315903378125998 -0.99988174106924999 -0.011386833939145 0.033386947266599201 2.5131526236468199e-06 0.70817628311603897 -0.52281317154725104 1.6318009551939301 -3.8324038656893497e-05 8.8470990642695106 0.0024950363679205 -0.0078905551150125 -3.83240386399031e-05; ...
2 2 2.125 0.99983069336317099 0.005884073319954 -0.017434513050221801 6.69240391223916e-06 -0.044105001908081101 0.12695601995508499 4.2903164219528098e-05 0.028252555699528 -0.12580164647513301 2.9547405187136402 0.12821901660537199 -0.18413249701553 1.01652895223119 0.0144247824004587 0.0049949240383245002 -0.99988348140498395 -0.011258629910544901 0.0330003694219973 2.4313352083818701e-06 0.69450101565321098 -0.52354946829684801 1.6339981083458099 -3.8562493045111602e-05 8.8470573550310601 0.0026166822815740002 -0.0083835785341261002 0.0001677210111763; ...
2 3 2.1000000000000001 0.99981543590381905 0.0061502637682912002 -0.018200778503799801 6.7744251088377299e-06 -0.045356057347717298 0.12980365912844399 4.1368394449770699e-05 0.018296842669703401 -0.123580992143841 2.94242774103017 0.12993892035833901 -0.183536967575403 1.01648834772299 0.014823437006172901 0.0051308348728499997 -0.999876962555309 -0.0117315222623657 0.034428465518428 2.74562807303544e-06 0.74658128305517502 -0.52081213044703301 1.62583328612332 -3.7709398206592098e-05 8.8455488614880693 0.0023258019717269001 -0.0070839490687898002 -3.7709369465788199e-05; ...
3 1 1.3500000000000001 0.99999109949138099 -0.0028568040813894001 0.0031045960402408001 3.3043700814066401e-05 -0.113042971125233 0.18074212543545301 0.0003950421243602 -0.130086420153846 -0.0054487851845399999 2.1189520356654601 0.588859283200862 -0.043243394596751299 0.38215445734634002 0.0344328371137258 0.023815794610064601 -0.99912320944685795 0.062161041007458097 -0.094238935244185001 -0.0001040853873015 6.7949761644626596 -0.35549740839192501 0.57338672509786504 -0.00030827197546820002 8.9055314840698596 0.0198012164121537 -0.038427256023033998 -0.00030827197546799998; ...
3 2 0.074999999999999997 1 2.5701597230939e-31 3.3524620222294799e-18 1.17891248199258e-31 2.1070117072644699e-29 2.8862067858451598e-16 1.0681706337886999e-29 -0.95125000000000004 -4.9638669014799098e-37 2 0.65000000000000002 -5.9655595613052208e-35 0 -7.6435562737653696e-21 6.0994939808353895e-34 -1 4.9091898689988401e-32 6.2368905297311997e-19 5.182072229332e-54 8.8486200000000004 7.6550686592099086e-30 1.94180913975043e-16 1.5397543042747198e-29 8.8486200000000004 7.6550686592099086e-30 1.94180913975043e-16 1.5397543042747198e-29; ...
3 3 0.074999999999999997 1 2.5701597230939e-31 3.3524620222294799e-18 1.17891248199258e-31 2.1070117072644699e-29 2.8862067858451598e-16 1.0681706337886999e-29 -0.95125000000000004 -4.9638669014799098e-37 2 0.65000000000000002 -5.9655595613052208e-35 0 -7.6435562737653696e-21 6.0994939808353895e-34 -1 4.9091898689988401e-32 6.2368905297311997e-19 5.182072229332e-54 8.8486200000000004 7.6550686592099086e-30 1.94180913975043e-16 1.5397543042747198e-29 8.8486200000000004 7.6550686592099086e-30 1.94180913975043e-16 1.5397543042747198e-29; ...
4 1 1.9750000000000001 0.99985845142375696 0.0093771796003942007 -0.0139694503661999 8.7002703672775296e-06 -0.0622263943460451 0.090044204641457196 3.3879350161926099e-05 0.0156490084248113 -0.18908207308476699 2.7445736016944799 0.24685744549316499 -0.28144723079140699 0.79661049268120399 0.011878769646593 0.0081127142890358005 -0.999896533996667 -0.019472845768611802 0.028820285597214002 2.4975519413560902e-06 2.4738299732787601 -0.798821434495119 1.2604558825828001 -3.6045120782718501e-05 8.8481288021991507 0.0029565833125335 -0.0045953373365439998 -3.6045120773708903e-05; ...
4 2 1.9750000000000001 0.99986176969478302 0.0092644898929301004 -0.013806181749027899 8.6806243928950401e-06 -0.061783560124433298 0.089554795140486698 3.4470055962030298e-05 0.014179690127774799 -0.190107699402604 2.7474441074793199 0.24643988073109099 -0.28173250624343099 0.79643700281427199 0.011776172425844699 0.0080434457337492 -0.99989830720115003 -0.019250105198938799 0.028483797833231801 2.4155697703809802e-06 2.4624314473174298 -0.80009071339664695 1.26238021994589 -3.6392987261263199e-05 8.8480201584180094 0.0032419822358622 -0.0051313620696187999 0.00022183470545250001; ...
4 3 1.95 0.999852094562384 0.0095893749530368 -0.014277002767452199 8.8995510564671901e-06 -0.063070943036657806 0.090981101561680794 3.2389076929906799e-05 0.0021346732248889999 -0.18717304891942799 2.7392128606920298 0.247639263423371 -0.28091313313626298 0.796711595118895 0.012068653737516999 0.0082408348295814008 -0.99989321241734397 -0.019881587972618301 0.0294388222254219 2.6567542519635401e-06 2.4960222753304899 -0.79647805839020702 1.2569056922742099 -3.54126873463775e-05 8.8468789410230606 0.0028685865035264998 -0.0043167550307170004 0.00023490929561569999; ...
7 1 1.9750000000000001 0.99920555762627605 -0.0102584004550971 -0.038491835383738703 -0.0011821326728578001 -0.64663771873389397 -0.39165274308561099 -0.0013677095889348999 -0.017037782090596299 0.226875069528541 2.4518272236279501 0.34865815203748501 -0.31065822782909203 0.354065085067921 0.0084460108131022994 0.037106999741207798 -0.99927560536198001 -0.066458104855170605 0.029586185706742499 0.00053693766790589999 5.5103652999744996 0.40988237794145499 1.2121654939939099 0.0028158965774839999 8.7500314953605596 0.062071126367660497 0.185713123861279 0.0028158965774490998; ...
7 2 1.9750000000000001 0.99917877363843599 -0.0109574946855149 -0.038990247401840199 -0.0012133540912328 -0.64392126636587699 -0.37911899289617301 -0.0013294419770472001 -0.018250021784633901 0.22603922920499001 2.4549433708094601 0.34783646697563397 -0.31110740458957797 0.35434691887058301 0.0082595314899957008 0.036932826687600902 -0.99928361662364396 -0.067023646704236994 0.028711415410499701 0.00050717313918949996 5.4960817873858998 0.41606623939979398 1.2137050030574901 0.0028424072468967001 8.6567504354900304 0.077088923842702398 0.17189739294263001 0.0024509142920208001; ...
7 3 1.9750000000000001 0.99907674865857499 -0.0135563095503275 -0.040744380961448397 -0.0013312329830311 -0.62595137393364597 -0.32395412777187599 -0.0010782758878292 -0.0231233471533051 0.22268768871061501 2.4673128614849298 0.34460435379592103 -0.31282467602393399 0.35508258141645599 0.0075534602235100999 0.036205108251087699 -0.99931583364578902 -0.069524171734639303 0.024898577875257399 0.00037656527479290001 5.4409394610049802 0.43562355579810702 1.2149631231518401 0.0028738635871491001 8.6107940021855907 0.106611550603778 0.15825954708690801 0.0016418495108412; ...
8 1 0.94999999999999996 0.93948271282408902 -0.032966819867479902 -0.33160918940532502 0.079503248955358999 0.45148423792818698 -0.93708590300031702 -0.21381089132396799 -1.5180332816420199 -0.31205891840604899 2.2273345732345602 -1.1978818504233399 -0.55800145362398301 -0.11530279032024 -0.71372904790312097 -0.061740199530561098 -0.69769548797539904 -0.29869912337657001 1.04782178097715 0.21284001067281499 8.3583861420163199 0.0123164762045464 -0.26747464782606001 0.0073576940060762 8.3583861500582408 -0.38160630406870899 0.55013857740290995 0.0073576939687196004; ...
8 2 0.94999999999999996 0.93948247247167904 -0.032968460189495702 -0.33160984029731 0.079502694100431703 0.45135733825792901 -0.93709121301334397 -0.213811096122518 -1.5180333063920499 -0.31205891974475403 2.2273345438530199 -1.1978823734525601 -0.55800148882266598 -0.115303365922651 -0.71372904278612503 -0.061740195750455702 -0.697695493544496 -0.29869923341483401 1.0478216384769901 0.212840137637375 8.35838860367382 0.0124115821220269 -0.26746198500018797 0.0073587344428151999 8.3583886117210806 -0.38147658244280702 0.55031387967107503 0.0073587344054105996; ...
8 3 0.94999999999999996 0.93948247247143801 -0.0329684601376804 -0.33160984029930701 0.079502694116438802 0.45135734085671703 -0.93709121318451205 -0.21381109611928201 -1.5180333063875699 -0.31205891974132199 2.2273345438424701 -1.19788237346042 -0.55800148881412204 -0.11530336590953701 -0.71372904278124805 -0.0617401957520365 -0.69769549354934501 -0.29869923340673799 1.04782163847653 0.21284013762319101 8.3583886036650394 0.012411580009018 -0.26746198480615102 0.0073587344145184001 8.3583886117123107 -0.38147658510599902 0.55031387644823404 0.0073587343771137001; ...
9 3 1.8 0.99421256487830101 -0.036776330301380999 0.0988160322215276 0.020597794631146301 0.28816087401429502 -0.37811685734787998 -0.056743646019900298 -0.45962817976627801 -0.049245404033282002 1.41249689713505 1.4393064549683201 0.1997544916523 -0.66006208664821597 0.061276415704929803 0.045747786614933901 -0.99707188351602405 0.050074942424713602 -0.43993887983846602 -0.017107910966152402 13.025150961577401 -0.65448338996405497 0.17190077427655401 0.0027743154399299998 10.411909310346401 0.081711958247642394 -0.072698867836350503 0.0027743154399482001];
end


function [z,s]=ray_chart32(x,v,c)
z=motion_chart24(x);z(7:9)=z(7:9)-v(:);s=norm(c.C*z);
end

function d=ray_gap32(p,P,G,pl)
% Reference vertical geometry, exact support of each oriented ellipsoid.
% Each gap is affine in p, with unit normal (capsule min uses fixed offsets).
d=inf;
for k=1:numel(pl)
 a=pl(k);h=a.n'*(p-a.c)-a.support;delta=P.cableL*a.n(3);
 if a.body==1,h=h+delta-G.droneSafetyRadius;elseif a.body==2,h=h+min(0,delta)-G.cableSafetyRadius;else,h=h-G.loadSafetyRadius;end
 d=min(d,h);
end
end

function [pl,d,valid]=ray_planes32(p,v,P,G,parts,o)
% Finite directions, not an exact separation oracle. The ray condition
% n'*v >=0 is analytic; keep these planes for the witness forever.
x=hover(P);x(8:10)=p;pl=makeplanes(x,P,G,parts,o);valid=true;d=-inf;
[aa,bb,cc]=ndgrid(-1:1,-1:1,-1:1);grid=[aa(:)';bb(:)';cc(:)'];
for j=1:3*numel(parts)
 a=parts(ceil(j/3));b=pl(j).body;A=diag(plane_axes31(a))*a.R';old=pl(j).n;
 pc=p-a.center(:);pq=pc+[0;0;P.cableL];V=[pc,pq];N=[old,grid,V,(A'*A)\V];
 if norm(v)>0
  ev=v/norm(v);N=[N, N-ev*(ev'*N),ev];
  % Small inward perturbation of tangent candidates to make the actual
  % evaluated rate nonnegative even in floating point arithmetic.
  N=[N,N+1e-10*ev];
 end
 N=N(:,vecnorm(N)>1e-12);N=N./vecnorm(N);delta=P.cableL*N(3,:);val=pc'*N-vecnorm(A*N);
 if b==1,val=val+delta-G.droneSafetyRadius;elseif b==2,val=val+min(0,delta)-G.cableSafetyRadius;else,val=val-G.loadSafetyRadius;end
 val(v'*N<0)=-inf;[mx,i]=max(val);if ~isfinite(mx),valid=false;return;end
 pl(j).n=N(:,i);pl(j).support=norm(A*N(:,i));
end
valid=all(v(:)'*[pl.n]>=0);d=ray_gap32(p,P,G,pl);
end

function [ok,s,d,res]=ray_member32(x,v,c,P,G,pl,r)
% Only physical states in the unit/tangent manifold are included. For an
% enclosure r, only its physically admissible points are considered.
[~,s]=ray_chart32(x,v,c);ib=[1 2 4 5 6];for j=1:5,s=s+norm(c.C(:,c.ix{j}),2)*r(ib(j));end
 d=ray_gap32(x(8:10),P,G,pl)-r(3);
 res=min([c.R-s;d-c.ell*s;x(1)-r(1);-x(16)-r(5);(v(:)'*[pl.n])']); % diagnostic mixed-unit reserve, not a distance
 ok=all(isfinite([s;d;res]))&&s<=c.R&&d>=c.ell*s&&x(1)>r(1)&&-x(16)>r(5)&&all(v(:)'*[pl.n]>=0);
end

function [u,used,valid,ms,s0,s1,margin]=ray_select32(x,v,nom,c,P,G,pl,parts,o)
% First construct a proven witness. Candidate may be ANY physical input;
% its hold and endpoint are certified separately. No QP or future sequence.
% No real-time preemption claimed: measured elapsed time is diagnostic.
tm=tic;[member,s0,d]=ray_member32(x,v,c,P,G,pl,zeros(6,1));[z,~]=ray_chart32(x,v,c);
u=c.u0+c.K*z;used=false;valid=false;s1=NaN;margin=NaN;
if ~member,ms=1000*toc(tm);return;end
% Analytic witness proof from motion_certificate24 (translation in velocity
% is an EXACT symmetry for the disturbance-free common model).
s1=(c.rho+c.endGain*s0)*s0;
valid=all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1])&&s1<=c.R&&d>=c.ell*s0;
if ~valid,ms=1000*toc(tm);return;end
margin=min(c.R-s1,d-c.dispGain*s0-c.ell*s1);
nom=min([20;1;1;1],max([0;-1;-1;-1],nom));
% Identical witness needs no interval integration.
if norm(nom-u)<=1e-14,used=true;ms=1000*toc(tm);return;end
% Full input candidate: existing higher-order endpoint tube. Fixed planes
% may be conservative, but no arbitrary input box is imposed on candidate.
of=o;of.fixedPlanes=pl;b=taylor_tube19(x,nom,P,c.H,parts,of,zeros(6,1));
if b.passed
 [post,ss,dd]=ray_member32(b.endCenter,v,c,P,G,pl,b.endRadius);
 if post,u=nom;used=true;s1=ss;margin=min(c.R-ss,dd-c.ell*ss);end
end
ms=1000*toc(tm);
end

function r=moving_kernel32(P,H)
% Constructive joint invariant family, not a test of the whole safe set.
% Free constant reference velocity and position; per-body support planes.
o=opts();o.geometryMode=1;o.substeps=max(4,ceil(H/.005));G=CBF_COMMON_GEOMETRY(P);c=motion_certificate24(P,H);c.H=H;
% Cases include arbitrary horizontal directions, climb, oriented ellipsoids,
% multiple obstacles and nonmember approach. Tangent rays are allowed.
sc={ 'horizontal_pass',[0;-1.4;2],[.65;0;0],obs([1;0;2],.4); ...
 'diagonal_pass',[-1.5;-1.5;2],[.65;-.3;0],ell25([.8;.8;2],[.25;.55;.38],[45;20]); ...
 'opposite_direction',[1.5;0;2],[-.8;0;0],obs([0;1.5;2],.4); ...
 'climb_3d',[0;0;2],[.4;.3;.25],ell25([0;-2;3],[.3;.6;.4],[90;35]); ...
 'two_obstacles',[0;0;2],[.7;0;0],[ell25([1;1.6;2],[.3;.5;.4],[45;20]),ell25([1;-1.6;3],[.4;.55;.25],[-45;30])]; ...
 'near_ground',[0;0;G.loadSafetyRadius+.02],[.6;0;0],obs([0;2;1],.4); ...
 'head_on',[-1.5;0;2],[.65;0;0],obs([1;0;2],.4); ...
 'descending',[0;0;2],[0;0;-.3],obs([4;0;2],.4)};
rows=cell(0,17);plans=cell(0,10);bad=false;N=max(1,round(2/H));
for j=1:size(sc,1)
 p=sc{j,2};v=sc{j,3};parts=sc{j,4};[pl,d,pok]=ray_planes32(p,v,P,G,parts,o);x=hover(P);x(8:10)=p;x(11:13)=v;
 if j<=6
  y=zeros(13,1);y(4)=.2;y(7+mod(j,3))=.2;y(10)=.2;y(12)=.1;z=c.C\(y/norm(y))*(.3*c.R);x=motion_unchart24(z,p);x(11:13)=x(11:13)+v;
 end
 [member,s0]=ray_member32(x,v,c,P,G,pl,zeros(6,1));member=member&&pok;done=0;used=0;mm=0;minphys=inf;miss=0;
 bad=bad||(member~=(j<=6));
 if member
  for k=1:N
   % Stress arbitrary full-box requests, but not all cycles; include valid
   % witness and slight perturbations, both signs of thrust/torque.
   [z,~]=ray_chart32(x,v,c);nom=c.u0+c.K*z;
   if mod(k,4)==2,nom=nom+c.U.*[.02;-.02;.01;.01];elseif mod(k,4)==3,nom=[20;1;-1;.5];elseif mod(k,4)==0,nom=[0;-1;1;-.5];end
   [u,ac,wi,ms,s,ub,marg]=ray_select32(x,v,nom,c,P,G,pl,parts,o);bad=bad||~wi;if ~wi,break;end
   [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,odeset('RelTol',1e-12,'AbsTol',1e-14));phys=inf(9,1);
   for a=1:size(X,1),xx=X(a,:)';phys=min(phys,group_min16(gaps(xx,zeros(6,1),u,P,G,pl,o),pl)');end
   xn=traj_normalize25(X(end,:)');[post,ss,dd]=ray_member32(xn,v,c,P,G,pl,zeros(6,1));
   bad=bad||~post||min(phys)<-1e-8||ss>ub+1e-8;
   done=done+1;used=used+ac;mm=max(mm,ms);miss=miss+(ms>=1000*H);minphys=min(minphys,min(phys));
   rows(end+1,:)={sc{j,1},H,k,norm(v),s/c.R,ub/c.R,ss/c.R,dd-c.ell*ss,wi,ac,post,ms,min(phys),u(1),norm(u(2:4)),norm(xn(8:10)-p),marg}; %#ok<AGROW>
   x=xn;
  end
 end
 if ~isfinite(minphys),minphys=NaN;end
 plans(end+1,:)={sc{j,1},H,norm(v),d,member,s0/c.R,done,used,mm,miss}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','REV032 translating joint invariant family with exact Galilean symmetry. Fixed witness velocity, static per-part oriented supports, outward ray condition and all physical constraints. Analytic witness everywhere in family; arbitrary full-box candidate separately certified for hold and endpoint. Not a general obstacle approach/turning certificate; small relative-error neighborhood, exact model/real arithmetic; no WCET. ODE numerical audit only.','certificate',c,'cases',cell2table(rows,'VariableNames',{'Case','Dt','Step','ReferenceSpeed','InitialRatio','EndpointUpperRatio','ODEEndpointRatio','NextBarrier','Witness','NominalAccepted','PostMember','OnlineMs','ODEPhysicalMin','Thrust','TorqueNorm','Travel','Reserve'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','ReferenceSpeed','InitialRayGap','InitialMember','InitialRatio','AppliedSteps','NominalAccepted','MaxMs','DeadlineMisses'}));
end

function [x,u,dx,info]=circle_state32(t,p,r,w,P)
% Exact rotating relative equilibrium with CONSTANT real body torque and
% thrust. Load, cable and drone are all on coaxial circles.
e=[cos(w*t);sin(w*t);0];et=[-sin(w*t);cos(w*t);0];ez=[0;0;1];M=P.m+P.mL;L=P.cableL;g=P.gravity;
eta=hypot(g,r*w*w);qr=r*w*w/eta;qz=-g/eta;q=qr*e+qz*ez;qd=w*qr*et;
Fr=-M*r*w*w+P.m*L*w*w*qr;Fz=M*g;T=hypot(Fr,Fz);beta=atan2(Fr,Fz);
Q=qmul28([cos(w*t/2);0;0;sin(w*t/2)],[cos(beta/2);0;sin(beta/2);0]);om=w*[-sin(beta);0;cos(beta)];tau=cross(om,P.J(:).*om);
wc=w*(ez-qz*q);x=[Q;om;p+r*e;r*w*et;q;wc];u=[T;tau];
dx=[.5*qmul28(Q,[0;om]);zeros(3,1);r*w*et;-r*w*w*e;qd;-w*qz*qd];
info=struct('rQ',r-L*qr,'zQ',p(3)-L*qz,'eta',eta,'beta',beta,'qr',qr,'qz',qz);
end

function [m,detail]=circle_certificate32(p,r,w,P,G,parts,o)
[x,u,~,a]=circle_state32(0,p,r,w,P);[~,d]=CBF_COMMON_MODEL(x,u,P);L=P.cableL;M=P.m+P.mL;
% Exact swept center curves (radial-height coordinates). Need nonnegative
% radial coordinate along cable; enforced as separate condition.
rr=[a.rQ;r];zz=[a.zQ;p(3)];ra=[G.droneSafetyRadius,G.cableSafetyRadius,G.loadSafetyRadius];v=inf(9,1);
for j=1:numel(parts)
 b=parts(j);A=b.R*diag(plane_axes31(b));outer=norm(A,2);target=[norm(b.center(1:2)-p(1:2));b.center(3)];
 for k=1:3
  if k==1,a0=[rr(1);zz(1)];a1=a0;elseif k==2,a0=[rr(1);zz(1)];a1=[rr(2);zz(2)];else,a0=[rr(2);zz(2)];a1=a0;end
  D=a1-a0;alpha=0;if dot(D,D)>0,alpha=min(1,max(0,dot(target-a0,D)/dot(D,D)));end
  dif=a0+alpha*D-target;dist=norm(dif);gap=dist-outer-ra(k);
  % For closest point on swept radial segment: separating direction in
  % radial-height coordinates. Any obstacle point differs from the
  % center in radial coordinate by <= horizontal extent and in height
  % by <= vertical extent. Radial-height projection is 1-Lipschitz.
  if dist>1e-12
   n=dif/dist;rho=min(outer,abs(n(1))*norm(A(1:2,:),2)+abs(n(2))*norm(A(3,:)));
   % dist is exact minimum center separation over all phases. The chosen
   % radial-height plane also separates the entire radial segment from
   % the projected obstacle enclosure (not a fixed world plane).
   gap=max(gap,min(n'*([a0 a1]-target))-rho-ra(k));
  end
  v(k)=min(v(k),gap);
 end
end
v(4:6)=[zz(1)-ra(1);min(zz)-ra(2);zz(2)-ra(3)]-o.groundZ;
v(7)=d.b3(3)-cosd(o.bodyDeg)-o.bodyRatePenalty*norm(x(5:6))^2;
v(8)=-x(16)-cosd(o.cableDeg)-P.m*L/(2*M*P.gravity)*norm(d.pTdot)^2;
v(9)=P.mL*a.eta-o.tensionMin;
m=min([v;u-[0;-1;-1;-1];[20;1;1;1]-u;a.rQ]);detail=v;
end

function r=rotating_orbit32(P,H)
% Exact invariant orbit benchmark, NOT an open robust neighborhood. Full
% 19-state common dynamics, no flat virtual input used by the plant.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;
sc={ 'circle_sphere',[0;0;2],1.6,.7,obs([0;0;2],.4); ...
 'circle_ellipsoid',[0;0;2],2.2,.9,ell25([0;0;2],[.35;.8;.45],[45;25]); ...
 'circle_two',[0;0;2.3],2.4,1.05,[ell25([0;0;2.2],[.5;.7;.4],[90;35]),obs([4;0;3],.35)]; ...
 'circle_low',[0;0;.8],1.8,.65,ell25([0;0;1],[.25;.55;.3],[0;55]); ...
 'circle_fast',[0;0;2],1.8,2.5,obs([0;0;2],.4); ...
 'circle_intersection',[0;0;2],1.6,.7,obs([1.6;0;2],.4)};
rows=cell(0,16);bad=false;
for j=1:size(sc,1)
 p=sc{j,2};rad=sc{j,3};w=sc{j,4};parts=sc{j,5};[m,detail]=circle_certificate32(p,rad,w,P,G,parts,o);ok=m>=0;bad=bad||(ok~=(j<=4));
 for k=1:32
  t=(k-1)*2*pi/(32*w);[x,u,dx,a]=circle_state32(t,p,rad,w,P);f=CBF_COMMON_MODEL(x,u,P);err=norm(f-dx,inf);bad=bad||err>1e-9;
  [xn,un]=circle_state32(t+H,p,rad,w,P);bad=bad||norm(u-un)>1e-12;[~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 H],x,odeset('RelTol',1e-12,'AbsTol',1e-14));oe=norm(X(end,:)'-xn,inf);bad=bad||oe>1e-8;
  if ok
   % At actual phase choose any valid supporting plane; circle_certificate32
   % is the analytic global-in-phase proof, sampled geometry is independent.
   of=o;of.planeMode='CLOSEST';pl=makeplanes(x,P,G,parts,of);phys=min(gaps(x,zeros(6,1),u,P,G,pl,of));bad=bad||phys<-1e-8;
  else,phys=NaN;end
  rows(end+1,:)={sc{j,1},H,k,rad,w,rad*w,abs(a.beta)*180/pi,acosd(-a.qz),u(1),norm(u(2:4)),m,ok,err,oe,phys,min(detail(1:6))}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','REV032 exact nonhover circular relative equilibria with constant physical ZOH input; all-phase geometry by swept radial-height segment and oriented obstacle support upper bound, plus ground/body/cable energy/tension/input. Invariant orbit only, no neighborhood or entry proof. ODE/identity diagnostics. Static obstacles, exact model, real arithmetic.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Phase','Radius','AngularRate','Speed','BodyTiltDeg','CableTiltDeg','Thrust','TorqueNorm','GlobalMargin','OrbitCertified','DynamicsIdentityError','ODEEndpointError','SampledPhysicalMin','GlobalGeometryMin'}));
end

function r=kernel_coverage32(P,H)
% Actual REV031 start states at 3 phases of each geometry-renewal run,
% plus all rejected states. No online use of logged future information.
D=kernel_data32();sc=active_cases26();G=CBF_COMMON_GEOMETRY(P);o=opts();c=motion_certificate24(P,H);rows=cell(0,12);
for k=1:size(D,1)
 id=D(k,1);x=D(k,4:22)';parts=sc{id,3};z=motion_chart24(x);v=x(11:13);
 % Unconstrained best reference velocity in the C norm (not a viability
 % optimizer); project vertical component for the infinite ground ray.
 J=c.C(:,7:9);vstar=J\(c.C*z);V=[v,vstar,[0;0;0]];V(3,:)=max(0,V(3,:));
 for j=1:3
  vv=V(:,j);tm=tic;[pl,d,pk]=ray_planes32(x(8:10),vv,P,G,parts,o);[ok,s,~,res]=ray_member32(x,vv,c,P,G,pl,zeros(6,1));ms=1000*toc(tm);
  rows(end+1,:)={sc{id,1},D(k,2),D(k,3),H,j,norm(v),norm(vv),s/c.R,d,d-c.ell*s,ok&&pk,ms}; %#ok<AGROW>
 end
end
r=struct('passed',true,'scope','Actual REV031 logged states: membership coverage diagnostic for new translating invariant family; finite velocity/plane proposals only. Nonmembership is not a proof of physical impossibility. PASS_CHECK denotes completed diagnostic, not successful membership. H configurable; recorded sample states from 25 ms.','cases',cell2table(rows,'VariableNames',{'Case','SnapshotType','Time','Dt','VelocityProposal','ActualSpeed','ReferenceSpeed','MotionRatio','RayGap','Barrier','Member','Ms'}));
end

function D=kernel_data32()
D=[...
1 1 0 1 0 0 0 0 0 0 -1 0 2 0.65000000000000002 0 0 -0 -0 -1 0 0 0; ...
1 2 1.5 0.99999751835585005 0.0010725973677236001 -0.0019513860021348999 7.0069246994754696e-05 0.026611473966344001 -0.089479534784299694 -0.00016268624800619999 -0.16122758344673899 -0.066422401788962401 2.4888666157967898 0.36457469827737998 -0.14971740785281101 0.67190951577253799 0.0011483022757819001 0.0069685843822056004 -0.99997505980578905 -0.0569137870035007 0.14454654948829901 0.0009419540886442; ...
1 3 2.9750000000000001 0.99989485217816398 -0.0086008827575887008 0.011674987087904201 6.3874052336969494e-05 0.00033347731767010002 -0.048284143826632098 -0.0001414705407514 0.70922954909624003 -0.17881101204088101 2.7890883461009301 0.79571479112300303 0.028111330076843601 -0.40790476434172201 -0.0088833579650945006 -0.0121556948223726 -0.99988665609390404 0.0087880903828896004 -0.041314555312897301 0.00042418745246750001; ...
2 1 0 1 0 0 0 0 0 0 -1 0 2 0.65000000000000002 0 0 -0 -0 -1 0 0 0; ...
2 2 1.5 0.99986020645400797 -0.0046709400453831002 0.016054278674578201 0.0001000254006065 0.041809433765783902 -0.111447609683429 -0.00025629374175430001 -0.083101661423544498 -0.028040893261877298 2.2955058486884501 0.42920235858071398 -0.10840259544255899 0.58312340278193697 0.038484357754802002 0.020700981034041398 -0.99904475555023498 -0.027734035690285 0.083588666914576504 0.00066367482866660002; ...
2 3 2.9750000000000001 0.999817687702933 -0.0116425773178139 0.0151340482488977 4.8304850413274899e-05 -0.0328100711704917 -0.0047271296379117998 -8.7816899877963894e-05 0.68173474295505898 -0.17899953370233199 2.7025834032946001 0.77112642357329497 0.0022731855131535002 -0.44550139705614999 -0.026300292586158201 -0.018576671050056299 -0.99948146651280201 0.0091513872464125002 -0.069430761854650996 0.0010496525415714; ...
3 1 0 1 0 0 0 0 0 0 -1 0 2 0.65000000000000002 0 0 -0 -0 -1 0 0 0; ...
3 2 1.5 0.99995930605857597 -0.0053893607362977001 0.0072339211847356998 0.00010678013606290001 -0.122839462852341 0.142491692962811 0.0001718589743068 -0.029514353776425001 -0.0046931639900502998 2.06525994537692 0.61347392237614395 -0.037756935906186402 0.19988819955985199 0.020654498258985 0.021284386478621499 -0.99956008653502104 0.053655690179696902 -0.050901105132934901 2.4843494550627398e-05; ...
3 3 2.9750000000000001 0.99994026583026996 -0.0091394939950103001 0.0059945258022023997 9.0117584267680594e-06 -0.050223446858219098 0.0209125788024884 -2.8266050010230101e-06 0.76455207995451802 -0.22154995112355599 2.42597841263018 0.62573702336969805 -0.108328272426876 -0.050033210459406799 -0.027743613365931601 -0.0250947766922936 -0.99930002706903098 -0.0211288430811069 -0.0057201546516120003 0.00073024761049949997; ...
4 1 0 1 0 0 0 0 0 0 -1 0 2 0.65000000000000002 0 0 -0 -0 -1 0 0 0; ...
4 2 1.5 0.99998419905542302 -0.0026593745573485002 0.0049524286975272001 5.3070184237752697e-05 0.085762538411333203 -0.085359890491720394 -8.6466861716316394e-05 -0.048309632844590701 -0.026875313853383102 2.0518314304427201 0.57165188203018402 -0.093499503859293301 0.045616992533197301 0.0095166376447603993 0.014050163946850099 -0.99985600288291798 -0.040713704588867902 0.047752264375842499 0.00028351039424520002; ...
4 3 2.9750000000000001 0.99999301575740296 -0.00061245378603419997 0.0036868250672596999 -2.56456245719534e-05 -0.018511733759829001 -0.0037376050820903 7.6021997239865199e-05 0.88028894878379604 -0.10994380902345401 2.0241997174479498 0.707429025878063 0.062812880099745103 -0.034571565651825599 -0.0015561334776971001 -0.0162982270824975 -0.99986596413847695 0.033355176888474398 -0.025541177628825299 0.00036441965084010002; ...
5 1 0 1 0 0 0 0 0 0 0 0 1.55 0 0 3.5267296051566099e-17 -0 -0 -1 0 0 0; ...
5 2 1.5 1 1.2638432867104698e-18 -1.075254452375e-18 -1.9267151476253301e-18 -2.9853807900437098e-18 3.19726792650832e-18 -5.7112796603595899e-18 -1.4634383549139499e-17 -8.1347318935407203e-18 0.99906076071704297 -4.5780212782102804e-17 -2.73574685986112e-17 -0.57686542633441196 9.2511792248420596e-18 6.36094757090214e-18 -1 4.5335826882961195e-18 -1.7971436197313201e-18 3.0509449637576401e-35; ...
5 3 2.9750000000000001 1 6.7260776616645406e-17 -5.3672182821455202e-16 1.9637878026291299e-16 4.3394418289202307e-15 -7.1559620514465303e-15 6.8823558290902795e-16 7.0975704001314396e-16 3.2338214462643901e-16 0.55236243246612404 4.3218517803368904e-15 2.2606693494376603e-15 -0.011326984384676501 -1.5350798770762501e-15 -9.0988820868638508e-16 -1 -1.5099027473865802e-15 1.4336449541195402e-15 1.0133646846591698e-30; ...
6 1 0 1 0 0 0 0 0 0 0 0 1.8500000000000001 0 0 -3.20611782286965e-17 -0 -0 -1 0 0 0; ...
6 2 1.5 1 -1.15605723472207e-18 1.0397705476467099e-18 1.7515592251155297e-18 1.8921885026224198e-18 -1.8108941843184798e-18 5.1920724185155795e-18 1.4449254248485601e-17 8.0221736788682e-18 2.3508538538936001 4.3281624587459299e-17 2.59028723590839e-17 0.52442311484946602 -8.0447221284791503e-18 -5.6063409509512798e-18 -1 -3.5022085015528005e-18 6.5659066782112502e-19 2.4493223081971603e-35; ...
6 3 2.9750000000000001 0.99999999999981504 -3.1793882752411001e-16 -6.0894412628843196e-07 -6.7900686090911302e-16 -7.4281356337774096e-16 -4.63981341559546e-06 -1.1502798894392801e-15 -5.19605077998411e-05 -3.7109318931172606e-15 2.5782837996050101 -0.00011253492994920001 -1.2003573598085501e-14 0.001638371102926 8.2228163655585499e-06 2.1862957330457801e-15 -0.99999999996619304 -1.5763913496556801e-15 3.0485589253845899e-05 5.3688137118410902e-20; ...
7 1 0 1 -1.4891093087547001e-18 0 0 0.0332074424651643 0 0 -1 0 2 0.55000000000000004 0.36651914291880899 0 -0 -4.7914518105398694e-18 -1 0.040971785548023297 0 0; ...
7 2 1.5 0.99989466715218001 0.0091399062434224 0.011273233177075299 0.0001758642294662 0.057633443932082903 -0.069923249995013106 -0.00055149909269850003 -0.19516063505214701 0.32963859649426802 2.21943400179316 0.46479764625112102 -0.065779770510819693 0.28789805523848799 0.018890555258976999 0.051156447324488201 -0.99851197530082003 -0.0234250932950665 0.031673315145395897 0.0011795364378432999; ...
7 3 2.9750000000000001 0.99996813949651098 -0.0047651530603870004 0.0064039433593332997 5.3081514976375002e-05 0.0075958356286280997 -0.026594299443481399 -0.00013428988696319999 0.53198840977266404 -0.0748685477178406 2.2679092692793899 0.59516618447494496 -0.34541133816215303 -0.28448618902675898 -0.010556590179414399 -0.0061149158669266002 -0.99992558033471901 -0.038724555054942003 -0.0212402684738454 0.00053872180380000001; ...
8 1 0 0.95975871096235699 0.25827816039662499 0.068874176105766696 0.086092720132208395 0 0 0 0 0 2 0 0 0 0.70710678118654802 -0 -0.70710678118654802 0 0.34999999999999998 0; ...
8 2 0.47499999999999998 0.98522509892094801 -0.10087996788676901 -0.079482074536690497 0.113301969809517 0.047159871727404497 -1.65519494189146 -0.30437782774788802 -0.60231598338379699 -0.054282358699398001 1.8356743889182401 -2.4523062621893001 -0.39893790235329901 0.67463141376789604 0.055233199337244 0.0870140492574666 -0.99467474529254596 -0.15210058437702401 2.2252783872161301 0.186221156390288; ...
8 3 0.94999999999999996 0.93948271281695495 -0.032966820471732501 -0.33160918937024197 0.079503248935442902 0.45148423630628198 -0.937085901939257 -0.213810891326733 -1.51803328219392 -0.31205891867542002 2.2273345745067399 -1.19788184972843 -0.55800145439267301 -0.11530279179628 -0.71372904851096097 -0.061740199304533699 -0.69769548737359199 -0.29869912347182198 1.0478217815648401 0.21284001150152401; ...
9 1 0 0.98765042005176196 0.13036039687202 -0.086906931248013103 0 0 0 0 -0.90000000000000002 -0.45000000000000001 2 0.55000000000000004 0.29999999999999999 0.282743338823081 0.422618261740699 -0 -0.90630778703665005 0 0.25 0; ...
9 2 1 0.98758866084119301 0.0129856214100909 -0.155497300816899 0.017905307960245 0.041735800353003602 1.0635029406424501 -0.048432081712485101 -1.2744367195333599 -0.24445924974994299 2.22174818699393 0.142661759309128 0.16961802937420001 -0.37248069218778701 -0.39273331715806897 -0.031242748981271499 -0.91912155465428702 -0.0857199061467072 -0.0052687981951897002 0.036806529730057901; ...
9 3 1.9750000000000001 0.997735021801056 -0.0101937412177873 0.066131911858248196 0.0068908740812427998 -0.00095010142453869995 -0.59416630320021402 -0.018901981314385401 -0.076626808157675502 0.089968571878345505 1.97869661832955 1.25197722732231 0.42607134342909803 -0.282935330229104 0.15416640217870201 0.0087434955687689005 -0.98800621036738101 0.062226821274553597 -0.0698471364020955 0.0090916200050523994; ...
1 4 1.8500000000000001 0.99983876983066899 0.0059467770601755003 -0.016943144235519701 7.03605765938292e-06 -0.0447905809004146 0.124256493353187 4.37311698588822e-05 -0.15042651893730399 -0.13085638745813 2.95314025630754 0.13169757329303899 -0.19029997335182899 1.0087515250167001 0.014139583810315701 0.0050946777895296003 -0.99988705183530202 -0.011427540418782 0.032172463211364598 2.3279311958177099e-06; ...
1 7 0.875 0.99993332361728804 -0.0048507614244519002 0.010476009136395899 0.0002677048032156 -0.124808627317537 0.163391855885092 5.7729128715751303e-05 -0.43589820587057798 -0.0042761486323752004 2.1039556710924399 0.60967988535822404 -0.037211111420200997 0.39898930332827198 0.023443015466456101 0.021949077394731099 -0.99948419848808001 0.062869040823956099 -0.061523142338560002 0.00012352739926040001; ...
1 8 0.875 0.999933323618727 -0.0048507613178154999 0.010476009048455699 0.00026770480055930001 -0.124808626958878 0.163391855001668 5.7729125569095997e-05 -0.435898205921886 -0.0042761486680429001 2.10395567121954 0.60967988516289096 -0.037211111529801097 0.39898930365780899 0.023443015443512599 0.021949077356470899 -0.99948419848945802 0.062869040558669598 -0.061523141959797502 0.00012352740226759999; ...
2 4 2.125 0.99982670053484801 0.0059548826511209001 -0.017638260285367101 6.6571295581998498e-06 -0.044434714204962297 0.12770459559771299 4.2622319343903697e-05 0.029937756519201299 -0.12520694407867899 2.95145211724632 0.12867734282403701 -0.18397380438905001 1.0165757051457001 0.0145322735660445 0.0050315903378125998 -0.99988174106924999 -0.011386833939145 0.033386947266599201 2.5131526236468199e-06; ...
2 7 1.1000000000000001 0.99999376447046495 0.0009198035294769 0.0034005701068952998 0.00024719345315200002 -0.23052610223369399 0.297106939402981 0.00050176789894440001 -0.287425865743346 -0.0022473878603183998 2.0780231141166001 0.62444658538446696 -0.023699775239181299 0.37229269312024899 0.018527512743800399 0.017322035419895201 -0.99967828743073195 0.071998865973154899 -0.073633528406477897 5.8496138650995203e-05; ...
2 8 1.2250000000000001 0.99985543238683305 -0.0081857518649470998 0.014900359297305901 0.00029510295933050002 -0.089883656144394503 0.096481925575350805 -0.00034909143578180002 -0.21105344976630699 -0.0067996676423333997 2.1268276044311101 0.59603902465171898 -0.0506880301640193 0.40434002788712498 0.025950416085108001 0.025103120303962102 -0.99934799207083702 0.049440713920111498 -0.041553313563934297 0.0002400457800999; ...
3 4 2.3250000000000002 0.99983709821941402 0.0098452892785273003 -0.0151276974050153 8.6270655656083292e-06 -0.063741635348774306 0.094407183577275205 3.1329252702455699e-05 0.245592523044627 -0.18138750710356599 2.7427902304774499 0.241295380405666 -0.27619406815700898 0.81152027267582505 0.012651044582477299 0.0083595925151869008 -0.99988502753264197 -0.0203055083142216 0.031087580894872201 2.9939618341423599e-06; ...
3 7 1.6000000000000001 0.99997995121095196 -0.0048578903536907999 0.0040603357935105003 0.0001084006377488 -0.17475534363064499 0.091726499114549803 6.2242317156991795e-05 0.038194632934106798 -0.0035593561076772001 2.04341255030055 0.63411104458966905 -0.0314257234124697 0.149728107360492 0.0098156430813543995 0.019666673225361999 -0.99975840837431595 0.058347750896993102 -0.027184157267730501 3.8107966078833602e-05; ...
3 8 1.6000000000000001 0.99997995121224903 -0.0048578901539238 0.0040603357129292 0.0001084006361516 -0.17475534352371799 0.091726498568307405 6.2242314558069497e-05 0.0381946328952096 -0.0035593561655390001 2.0434125500527101 0.634111044439153 -0.031425723600164497 0.14972810750350299 0.0098156430651294996 0.019666673171383299 -0.99975840837553798 0.058347750551330499 -0.027184156998497199 3.8107968502074403e-05; ...
4 4 1.9750000000000001 0.99985845142375696 0.0093771796003942996 -0.0139694503662 8.7002703672838892e-06 -0.062226394346045003 0.090044204641457098 3.3879350161919797e-05 0.015649008424811199 -0.18908207308476699 2.7445736016944799 0.24685744549316499 -0.28144723079140699 0.79661049268119999 0.011878769646593 0.0081127142890358005 -0.999896533996667 -0.019472845768611802 0.028820285597214099 2.4975519413576699e-06; ...
4 7 1.5 0.99999739860288706 0.0022775419034704002 -0.0001248461436217 1.9437440826517802e-06 -0.087984040449935005 0.0092502404125604995 3.8664664846938997e-06 -0.025015192740848301 -0.0001415360767521 2.0008664161438698 0.64978329273989599 -0.0020635034133996001 0.0046950647961978001 0.00023285607148090001 0.0022928678003949999 -0.99999734426412301 0.0153601859025695 -0.0014569056941829001 2.36221019426227e-07; ...
4 8 1.5 0.99999739860300796 0.0022775418528284 -0.00012484609438589999 1.9437440515884998e-06 -0.087983981104292494 0.0092502367397901998 3.8664629097063503e-06 -0.025015192747002701 -0.00014153611909419999 2.00086641474131 0.64978329270469004 -0.0020635035534283998 0.0046949536633495003 0.00023285609979910001 0.0022928679206475002 -0.99999734426384101 0.015360184744086699 -0.0014569056271706001 2.3622116309278401e-07; ...
7 4 1.9750000000000001 0.99920555762627605 -0.010258400455097001 -0.038491835383738703 -0.0011821326728578001 -0.64663771873389297 -0.39165274308561299 -0.0013677095889348 -0.0170377820905964 0.226875069528541 2.4518272236279501 0.34865815203748501 -0.31065822782909203 0.354065085067921 0.0084460108131022994 0.037106999741207798 -0.99927560536198001 -0.066458104855170605 0.029586185706742599 0.00053693766790589999; ...
7 6 1.7250000000000001 0.99989437929539804 0.0143204926899465 0.0024805972112932001 1.94952335933295e-05 0.040650328245652498 -0.061877884487483298 -0.00013358151698759999 -0.077814647617305693 0.31072569068109801 2.23410568487206 0.477831746553394 -0.15134931716064301 0.15357793467643099 0.0044351634822066997 0.042438807516440802 -0.99908922371401299 -0.045226622917488801 0.046500142204706302 0.0017744392353019; ...
7 7 1.3 0.99993352152273096 0.0087967088037084005 0.0074519420818555003 0.00019750590232459999 -0.032370368276404202 0.049725039568002498 -0.00034164283341660002 -0.28869287093721402 0.33466848706929297 2.1404027397265 0.524541969857799 0.0435888167568491 0.29412317489645201 0.011883425633173199 0.049248682831301502 -0.99871585119822903 0.023070813304956899 -0.016071925279527 -0.00051802607894199995; ...
7 8 1.2250000000000001 0.99993083394206095 0.010749249833492401 0.0047699596809932 0.0001686552472488 -0.065435412439697402 0.086932328202614303 -0.0001373369624846 -0.328340791691829 0.33009114565834002 2.1176413173552602 0.53254248909350699 0.078203143290722296 0.31296517519114297 0.0102827111615813 0.047044431739570701 -0.99883987069673397 0.035356652707653598 -0.026098822128666301 -0.00086524580569579995; ...
8 4 0.94999999999999996 0.93948271282408902 -0.032966819867479902 -0.33160918940532502 0.079503248955358999 0.45148423792818698 -0.93708590300031702 -0.21381089132396799 -1.5180332816420199 -0.31205891840604899 2.2273345732345602 -1.1978818504233399 -0.55800145362398301 -0.11530279032024 -0.71372904790312097 -0.061740199530561098 -0.69769548797539904 -0.29869912337657001 1.04782178097715 0.21284001067281499; ...
8 5 0.94999999999999996 0.93948271281695495 -0.032966820471732501 -0.33160918937024197 0.079503248935442902 0.45148423630628198 -0.937085901939257 -0.213810891326733 -1.51803328219392 -0.31205891867542002 2.2273345745067399 -1.19788184972843 -0.55800145439267301 -0.11530279179628 -0.71372904851096097 -0.061740199304533699 -0.69769548737359199 -0.29869912347182198 1.0478217815648401 0.21284001150152401; ...
8 6 0.94999999999999996 0.93948271281695495 -0.0329668204723726 -0.33160918937010497 0.0795032489357511 0.45148423632683499 -0.93708590193738694 -0.213810891327291 -1.51803328219467 -0.31205891867769497 2.2273345745068598 -1.19788184972909 -0.558001454397556 -0.115302791795968 -0.71372904851081997 -0.061740199304758402 -0.697695487373717 -0.298699123474855 1.04782178156459 0.212840011504213; ...
8 7 0.94999999999999996 0.93948271281695395 -0.032966820472411902 -0.33160918937009098 0.079503248935792997 0.45148423633052098 -0.937085901937314 -0.21381089132734701 -1.51803328219476 -0.31205891867793401 2.22733457450687 -1.1978818497291499 -0.55800145439806703 -0.11530279179594401 -0.71372904851080698 -0.061740199304781501 -0.697695487373728 -0.29869912347516803 1.0478217815645701 0.212840011504492; ...
8 8 0.94999999999999996 0.93948271281695395 -0.032966820472411902 -0.33160918937009098 0.079503248935792997 0.45148423633052098 -0.937085901937314 -0.21381089132734701 -1.51803328219476 -0.31205891867793401 2.22733457450687 -1.1978818497291499 -0.55800145439806703 -0.11530279179594401 -0.71372904851080698 -0.061740199304781501 -0.697695487373728 -0.29869912347516803 1.0478217815645701 0.212840011504492];
end


function E=rot3_32(phi)
E=[cos(phi),-sin(phi),0;sin(phi),cos(phi),0;0,0,1];
end

function x=orbit_world32(y,p,phi)
E=rot3_32(phi);x=y;x(1:4)=qmul28([cos(phi/2);0;0;sin(phi/2)],y(1:4));x(8:10)=p+E*y(8:10);x(11:13)=E*y(11:13);x(14:16)=E*y(14:16);x(17:19)=E*y(17:19);
end

function y=orbit_rot32(x,p,phi)
E=rot3_32(phi)';y=x;y(1:4)=qmul28([cos(phi/2);0;0;-sin(phi/2)],x(1:4));y(8:10)=E*(x(8:10)-p);y(11:13)=E*x(11:13);y(14:16)=E*x(14:16);y(17:19)=E*x(17:19);
end

function f=orbit_rhs32(x,u,P,w)
f=CBF_COMMON_MODEL(x,u,P);a=[0;0;w];f(1:4)=f(1:4)-.5*qmul28([0;a],x(1:4));
for j=[8 11 14 17],f(j:j+2)=f(j:j+2)-cross(a,x(j:j+2));end
end

function f=orbit_jac32(x,u,P,w,d,du)
% Exact directional derivative of the rotating polynomial vector field.
Q=x(1:4);om=x(5:7);q=x(14:16);wc=x(17:19);dQ=d(1:4);dw=d(5:7);dq=d(14:16);dc=d(17:19);a=[0;0;w];J=P.J(:);M=P.m+P.mL;L=P.m*P.cableL;
[~,v]=CBF_COMMON_MODEL(x,u,P);b=v.b3;bd=qmul28(qmul28(dQ,[0;0;0;1]),[Q(1);-Q(2:4)])+qmul28(qmul28(Q,[0;0;0;1]),[dQ(1);-dQ(2:4)]);bd=bd(2:4);
F=u(1)*b;dF=du(1)*b+u(1)*bd;qd=v.pTdot;dqd=cross(dc,q)+cross(wc,dq);S=q'*F-L*(qd'*qd);dS=dq'*F+q'*dF-2*L*qd'*dqd;
f=[.5*(qmul28(dQ,[0;om])+qmul28(Q,[0;dw])-qmul28([0;a],dQ));(du(2:4)-cross(dw,J.*om)-cross(om,J.*dw))./J;d(11:13)-cross(a,d(8:10));(dS*q+S*dq)/M-cross(a,d(11:13));dqd-cross(a,dq);-(cross(dq,F)+cross(q,dF))/L-cross(a,dc)];
end

function y=orbit_embed32(z,c)
% Exact physical manifold chart in a rotating frame, ||a||,||b||<1.
x=c.x0;a=z(1:3);b=z(13:14);d=z(15:16);s=sqrt(1-b'*b);y=x;
y(1:4)=qmul28(x(1:4),[sqrt(1-a'*a);a]);y(5:13)=x(5:13)+z(4:12);y(14:16)=c.E*b+x(14:16)*s;w=c.E'*x(17:19)+d;y(17:19)=c.E*w-x(14:16)*(b'*w/s);
end

function [z,ok]=orbit_chart32(y,c)
q0=c.x0(1:4);Q=qmul28([q0(1);-q0(2:4)],y(1:4));z=c.Lm*(y-c.x0);ok=Q(1)>0&&c.x0(14:16)'*y(14:16)>0;
end

function c=orbit_funnel32(p,rad,w,P,H,parts,o,G)
% Construct an invariant moving tube in the FULL 16-dimensional physical
% chart, not just the exact orbit. All bounds below are real arithmetic.
assert(P.dstx==0&&P.dsty==0);[x,u]=circle_state32(0,zeros(3,1),rad,w,P);[gm,detail]=circle_certificate32(p,rad,w,P,G,parts,o);assert(gm>0&&norm(orbit_rhs32(x,u,P,w),inf)<1e-10);
E=null(x(14:16)');Lm=zeros(16,19);D=zeros(19,16);Q=x(1:4);q=x(14:16);wc=x(17:19);
for j=1:4,e=zeros(4,1);e(j)=1;b=qmul28([Q(1);-Q(2:4)],e);Lm(1:3,j)=b(2:4);end
for j=1:3,e=zeros(4,1);e(j+1)=1;D(1:4,j)=qmul28(Q,e);end
Lm(4:12,5:13)=eye(9);D(5:13,4:12)=eye(9);Lm(13:14,14:16)=E';D(14:16,13:14)=E;Lm(15:16,17:19)=E';D(17:19,15:16)=E;D(17:19,13:14)=-q*(wc'*E);
assert(norm(Lm*D-eye(16),'fro')<1e-10);Jx=zeros(19,19);Ju=zeros(19,4);
for j=1:19,e=zeros(19,1);e(j)=1;Jx(:,j)=orbit_jac32(x,u,P,w,e,zeros(4,1));end
for j=1:4,e=zeros(4,1);e(j)=1;Ju(:,j)=orbit_jac32(x,u,P,w,zeros(19,1),e);end
A=Lm*Jx*D;B=Lm*Ju;F=[A B;zeros(4,20)];Et=expm(F*H);Ad=Et(1:16,1:16);Bd=Et(1:16,17:20);[K,S]=riccati(Ad,Bd);C=chol(S);Ci=C\eye(16);Ay=C*A*Ci;rho=norm(C*(Ad+Bd*K)*Ci,2);assert(rho<1);
% Polynomial ambient remainder: t=max(||delta X||,||delta u||)<=1.
% Unit reference quaternion/cable, no unit assumption for perturbed point.
[~,d]=CBF_COMMON_MODEL(x,u,P);T=u(1);W=norm(wc);qd=norm(d.pTdot);L=P.m*P.cableL;M=P.m+P.mL;
RF=T+3;FD=3*T+4;QD=2+W;RS=RF+FD+L*(2*qd+QD^2);SD=T+2*FD+L*(2*qd*QD+QD^2);
amb=norm([.5;max(P.J)/min(P.J);0;(RS+SD)/M;1;(RF+FD)/L]);
% Physical embedding remainder: ||delta X-Dz||<=e||z||^2 for ||z||<=.5.
e=3+W;de=norm(D,2)+.5*e;N=32;lin=0;
for j=0:N,Et=expm(F*(H*j/N));lin=max(lin,norm(C*(Et(1:16,1:16)+Et(1:16,17:20)*K)*Ci,2));end
% Bound variation between grid evaluations analytically (not sampled max).
prop=exp(norm(Ay,2)*H);lin=lin+H/(2*N)*prop*norm(C*(A+B*K)*Ci,2);kap=1.1*lin;
cz=norm(Ci,2)*kap;ku=norm(K*Ci,2);alpha=max(de*cz,2*ku);cb=norm(C*Lm,2)*(norm(Jx,2)*e*cz^2+amb*alpha^2);ce=H*prop*cb;
R=.5*min([(kap-lin)/ce;(1-rho)/ce;.5/cz;1/alpha]);assert(R>0&&isfinite(R));
% Uniform physical safety over every phase and every point of the hold.
% Ambient error norm dX<=de*cz*R and input error <=ku*R.
for j=1:60
 dx=de*cz*R;du=2*ku*R;dq=(1+W)*dx;cl=L/(2*M*P.gravity);
 phys=[detail(1:6)-(1+P.cableL)*dx;detail(7)-2*dx-o.bodyRatePenalty*(2*norm(x(5:7))+dx)*dx;detail(8)-dx-cl*(2*qd+dq)*dq;detail(9)-P.mL/M*(L*(2*qd+dq)*dq+du+3*T*dx);u-[0;-1;-1;-1]-du;[20;1;1;1]-u-du];
 if min(phys)>o.margin,break;end;R=R/2;
end
assert(min(phys)>o.margin&&lin+ce*R<kap&&rho+ce*R<1);
c=struct('x0',x,'u0',u,'E',E,'Lm',Lm,'D',D,'Jx',Jx,'Ju',Ju,'A',A,'B',B,'K',K,'C',C,'R',R,'rho',rho,'rhoBound',rho+ce*R,'ce',ce,'kap',kap,'lin',lin,'extent',R*norm(Ci(7:9,:),2),'inscribed',R/norm(C,2),'physical',min(phys),'amb',amb,'embedE',e,'embedD',de,'alpha',alpha,'cb',cb,'cz',cz,'ku',ku,'Ghold',H*prop*norm(C*B,2),'Gend',norm(C*Bd,2));
end

function [u,ub,a]=orbit_filter32(z,nom,c)
% One analytic certified input correction, all four channels jointly.
% Every state in the ellipsoid has the witness u_b; no solver failure.
s=norm(c.C*z);ubase=c.u0+c.K*z;nom=min([20;1;1;1],max([0;-1;-1;-1],nom));d=nom-ubase;nd=norm(d);
% Additional input deviation changes the linear hold by at most Ghold*d,
% and the endpoint by Gend*d. The same nonlinear bound holds since
% ||u-u0||<=2 ku s. The fixed closed ellipsoid is the endpoint target.
allow=.5*max(0,min([c.ku*s;((c.kap-c.lin)*s-c.ce*s*s)/max(c.Ghold,realmin);(c.R-c.rho*s-c.ce*s*s)/max(c.Gend,realmin)]));
a=1;if nd>0,a=min(1,allow/nd);end;u=ubase+a*d;ub=c.rho*s+c.Gend*norm(u-ubase)+c.ce*s*s;
end

function r=orbit_neighborhood32(P,H)
% All-phase full-dimensional physical neighborhood. Feedback at each tick
% uses retained phase. Analytic input projection; no numerical solver online.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;sc={ 'sphere',[0;0;2],1.6,.7,obs([0;0;2],.4); 'ellipsoid',[0;0;2],2.2,.9,ell25([0;0;2],[.35;.8;.45],[45;25]); 'two',[0;0;2.3],2.4,1.05,[ell25([0;0;2.2],[.5;.7;.4],[90;35]),obs([4;0;3],.35)]};
rows=cell(0,16);plans=cell(0,11);bad=false;
for j=1:size(sc,1)
 p=sc{j,2};rad=sc{j,3};w=sc{j,4};parts=sc{j,5};tm=tic;c=orbit_funnel32(p,rad,w,P,H,parts,o,G);setup=1000*toc(tm);errMax=0;
 for k=1:12
  y=sin((1:16)'*(k+.31));z=c.C\(y/norm(y))*(.8*c.R);phi=.37*k;x=orbit_world32(orbit_embed32(z,c),p,phi);
  for step=1:8
   tm=tic;yr=orbit_rot32(x,p,phi);[z,ok]=orbit_chart32(yr,c);s=norm(c.C*z);nom=c.u0+c.K*z;if mod(step,2)==0,nom=nom+[.4;.1;-.2;.1];end;[u,ub,ac]=orbit_filter32(z,nom,c);ms=1000*toc(tm);
   bad=bad||~ok||s>c.R||ub>c.R||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);
   [~,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,7),x,odeset('RelTol',1e-13,'AbsTol',1e-14));maxRatio=0;minPhys=inf;
   for a=1:size(X,1),xx=X(a,:)';[zz,ok]=orbit_chart32(orbit_rot32(xx,p,phi+w*H*(a-1)/(size(X,1)-1)),c);maxRatio=max(maxRatio,norm(c.C*zz)/max(s,realmin));of=o;of.planeMode='CLOSEST';pl=makeplanes(xx,P,G,parts,of);minPhys=min(minPhys,min(gaps(xx,zeros(6,1),u,P,G,pl,of)));bad=bad||~ok;end
   phi=phi+w*H;x=X(end,:)';[zn,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);sn=norm(c.C*zn);errMax=max(errMax,sn-ub);
   % Tolerance for numerical ODE cross-check only; not certificate gate.
   bad=bad||~ok||sn>ub+1e-9||sn>c.R+1e-9||minPhys<-1e-8||maxRatio>c.kap+1e-4;
   rows(end+1,:)={sc{j,1},H,k,step,s/c.R,ub/c.R,sn/c.R,maxRatio,c.kap,minPhys,ms,u(1),norm(u(2:4)),sn<=c.R+1e-9,ac,norm(u-nom)}; %#ok<AGROW>
  end
 end
 plans(end+1,:)={sc{j,1},H,rad*w,c.R,c.inscribed,c.extent,c.rho,c.rhoBound,c.physical,setup,errMax}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','REV032 full 16-dimensional rotating physical chart. Exact rotating polynomial dynamics, analytic Jacobian and explicit quadratic remainder, exact linear ZOH contraction, first-exit uniform all-phase physical margin. Every point in certified tube has held feedback witness and analytic joint-input projection; no future input sequence. Small real-arithmetic neighborhood, no entry/recovery/global certificate, no WCET. ODE diagnostics are numerical only.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Direction','Step','InitialRatio','EndpointUpperRatio','ODEEndpointRatio','ODEMaxHoldRatio','HoldBound','ODEPhysicalMin','OnlineWitnessMs','Thrust','TorqueNorm','ODEPostMember','NominalFraction','InputCorrection'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','Speed','MetricRadius','ChartInnerRadius','PositionOuterRadius','LinearRho','NonlinearRho','PhysicalReserve','OfflineMs','MaxODEExcess'}));
end

function [re,rf,dx,du]=orbit_reserve33(k,R,c,P)
% Bounds for ALL ||C z(0)||=s<=R, chart blocks <=k_i*s,
% and |u-u0|_i<=2||K_i C^-1||s. Return quadratic coefficients.
% Exact ambient polynomial expansion plus exact physical chart embedding.
W=norm(c.x0(17:19));T=c.u0(1);M=P.m+P.mL;L=P.m*P.cableL;
[~,v]=CBF_COMMON_MODEL(c.x0,c.u0,P);qd=norm(v.pTdot);
a=k(1);w=k(2);b=k(5);d=k(6);kg=2*vecnorm(c.K/c.C,2,2);
assert(a*R<=.5&&b*R<=.5);
% 1-sqrt(1-y^2)<=y^2, 1/sqrt(1-y^2)<=2,
% 1/sqrt(1-y^2)-1<=y^2 for y<=.5.
re=[a^2;0;0;0;b^2;2*b*d+W*b^3*R];
xg=[a;w;k(3);k(4);b;d+W*b]+R*re;
Q=xg(1);q=xg(5);wc=xg(6);U=kg(1);
% Delta F, Delta qdot, Delta S bounds divided by s. Remainder
% coefficients divided by s^2, S=q'*F-L*||qdot||^2.
DF=T*(2*Q+Q^2*R)+U*(1+2*Q*R+(Q*R)^2);
RF=T*Q^2+U*(2*Q+Q^2*R);
DQD=wc+W*q+wc*q*R;RQD=wc*q;
DS=T*q+DF+q*DF*R+L*(2*qd*DQD+DQD^2*R);
RS=RF+q*DF+L*(2*qd*RQD+DQD^2);
rf=[.5*Q*w;max(P.J)/min(P.J)*w^2;0;(RS+DS*q)/M;RQD;(RF+q*DF)/L];
dx=R*xg;du=R*kg;
end

function [g,lin,Gu]=orbit_gains33(c,H,N,ix,ia)
% Matrix variation-of-constants, analytic entrywise padding on each bin.
% Midpoint values are NOT assumed to be maxima. For |s|<=h/2,
% |exp(A*s)-I| <= (h/2) exp(|A|h/2)|A| entrywise.
A=c.A;B=c.B;K=c.K;C=c.C;Ci=C\eye(16);F=[A B;zeros(4,20)];
h=H/N;Z=(h/2)*expm(abs(A)*h/2)*abs(A);U=cell(7,1);
for j=1:6,U{j}=eye(16);U{j}=U{j}(ix{j},:);end;U{7}=C;
V=cell(12,1);for j=1:6,V{j}=c.Lm*c.Jx(:,ia{j});V{6+j}=c.Lm(:,ia{j});end
g=zeros(7,12);lin=zeros(6,1);Gu=zeros(7,1);D=(A+B*K)*Ci;
for l=1:N
 Et=expm(F*((l-.5)*h));E=Et(1:16,1:16);X=(E+Et(1:16,17:20)*K)*Ci;
 EV=cellfun(@(v)E*v,V,'UniformOutput',false);ED=E*D;EB=E*B;
 for j=1:7
  uj=U{j};pad=abs(uj)*Z;
  if j<=6
   % Integral of derivative from midpoint: <= h/2 exp(|A|h/2)|ED|.
   pd=(h/2)*abs(uj)*expm(abs(A)*h/2)*abs(ED);
   lin(j)=max(lin(j),norm(uj*X,2)+norm(pd,'fro'));
  end
  for i=1:12,g(j,i)=g(j,i)+h*(norm(uj*EV{i},2)+norm(pad*abs(EV{i}),'fro'));end
  Gu(j)=Gu(j)+h*(norm(uj*EB,2)+norm(pad*abs(EB),'fro'));
 end
end
end

function [ok,ge,gb,phys,dx,holdok]=orbit_radius33(R,k,c,P,G,o,detail,g,lin)
[re,rf,dx,du]=orbit_reserve33(k,R,c,P);coef=[re;rf];z=g*coef;gb=z(1:6);ge=z(7);
% Uniform physical constraints, for all phases and all holds. dx is in
% ambient block order Q,omega,p,v,q,wc. Use unit physical states.
Q=dx(1);w=dx(2);dp=dx(3);q=dx(5);wc=dx(6);T=c.u0(1);W=norm(c.x0(17:19));
[~,v]=CBF_COMMON_MODEL(c.x0,c.u0,P);qd=norm(v.pTdot);dqd=wc+W*q;L=P.cableL;M=P.m+P.mL;cl=P.m*L/(2*M*P.gravity);
geom=[dp+L*q;dp+L*q;dp;dp+L*q;dp+L*q;dp];
phys=min([detail(1:6)-geom;detail(7)-2*Q-o.bodyRatePenalty*(2*norm(c.x0(5:7))+w)*w;detail(8)-q-cl*(2*qd+dqd)*dqd;detail(9)-P.mL/M*(P.m*L*(2*qd+dqd)*dqd+du(1)+2*T*Q+T*q);c.u0-[0;-1;-1;-1]-du;[20;1;1;1]-c.u0-du]);
holdok=all(lin+gb*R<k)&&phys>o.margin;ok=holdok&&c.rho+ge*R<1;
end

function b=orbit_block33(c,p,rad,w,P,H,parts,o,G)
% Offline blockwise certificate, no grid-based inference of invariance.
% At fixed R the monotone coefficient bounds hold for every s<=R.
ix={1:3,4:6,7:9,10:12,13:14,15:16};ia={1:4,5:7,8:10,11:13,14:16,17:19};
[g,lin,Gu]=orbit_gains33(c,H,64,ix,ia);[~,detail]=circle_certificate32(p,rad,w,P,G,parts,o);best=0;
for factor=[1.01 1.03 1.1 1.3 1.6 2]
 k=factor*lin;lo=0;hi=min([.5/k(1);.5/k(5);1]);
 for j=1:45
  mid=(lo+hi)/2;[ok,~,~,~]=orbit_radius33(mid,k,c,P,G,o,detail,g,lin);
  if ok,lo=mid;else,hi=mid;end
 end
 R=.8*lo;[ok,ge,gb,phys,dx]=orbit_radius33(R,k,c,P,G,o,detail,g,lin);
 if ok&&R>best,best=R;b=struct('R',R,'k',k,'lin',lin,'ge',ge,'gb',gb,'Gu',Gu,'rhoBound',c.rho+ge*R,'phys',phys,'dx',dx);end
end
assert(best>0,'CBFMethod:BlockRadius','No block certificate');
F=expm([c.A c.B;zeros(4,20)]*H);b.Gend=norm(c.C*F(1:16,17:20),2);b.kg=2*vecnorm(c.K/c.C,2,2);b.ix=ix;b.Fcl=F(1:16,1:16)+F(1:16,17:20)*c.K;
% Enlarge the one-hold certified domain without imposing uniform contraction.
lo=b.R;hi=min([.5/b.k(1);.5/b.k(5);1]);
for j=1:45
 mid=(lo+hi)/2;[~,~,~,~,~,hk]=orbit_radius33(mid,b.k,c,P,G,o,detail,g,lin);if hk,lo=mid;else,hi=mid;end
end
b.extR=max(b.R,.8*lo);[~,b.extGe,b.extGb,b.extPhys,b.extDx,hk]=orbit_radius33(b.extR,b.k,c,P,G,o,detail,g,lin);assert(hk);
end

function [u,upper,alpha]=orbit_block_filter33(z,nom,c,b)
% Witness exists for every member. Optional full-input nominal direction
% projected into sufficient certified subset; not global minimum change.
s=norm(c.C*z);ub=c.u0+c.K*z;nom=min([20;1;1;1],max([0;-1;-1;-1],nom));d=nom-ub;nd=norm(d);
slack=b.kg*s-abs(ub-c.u0);active=abs(d)>0;
alpha=1;if any(active),alpha=min(alpha,min(.5*max(0,slack(active))./abs(d(active))));end
if nd>0
 alpha=min([alpha;.5*max(0,(b.k-b.lin)*s-b.gb*s^2)./max(b.Gu(1:6)*nd,realmin);.5*max(0,b.R-c.rho*s-b.ge*s^2)/max(b.Gend*nd,realmin)]);
end
u=ub+alpha*d;upper=c.rho*s+b.Gend*norm(u-ub)+b.ge*s^2;
end

function r=orbit_block_test33(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;
sc={'sphere',[0;0;2],1.6,.7,obs([0;0;2],.4);'ellipsoid',[0;0;2],2.2,.9,ell25([0;0;2],[.35;.8;.45],[45;25]);'two',[0;0;2.3],2.4,1.05,[ell25([0;0;2.2],[.5;.7;.4],[90;35]),obs([4;0;3],.35)]};
rows=cell(0,14);plans=cell(0,13);bad=false;
for j=1:size(sc,1)
 p=sc{j,2};rad=sc{j,3};w=sc{j,4};parts=sc{j,5};tm=tic;c=orbit_funnel32(p,rad,w,P,H,parts,o,G);b=orbit_block33(c,p,rad,w,P,H,parts,o,G);ms=1000*toc(tm);Ci=c.C\eye(16);
 plans(end+1,:)={sc{j,1},H,rad*w,c.R,b.R,b.R/c.R,c.extent,b.R*norm(Ci(7:9,:),2),b.R/norm(c.C,2),b.rhoBound,b.phys,ms,max(b.dx)};
 for k=1:16
  % Coordinate axes of the ellipsoid at 95% of radius, not only tiny states.
  e=zeros(16,1);e(k)=1-2*mod(k,2);z=Ci*e*(.95*b.R);phi=.37*k;x=orbit_world32(orbit_embed32(z,c),p,phi);
  for step=1:12
   tm=tic;[z,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);s=norm(c.C*z);nom=c.u0+c.K*z;if mod(step,2)==0,nom=nom+[.4;.1;-.2;.1];end
   [u,ub,al]=orbit_block_filter33(z,nom,c,b);rt=1000*toc(tm);
   bad=bad||~ok||s>b.R||ub>b.R||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);
   [tt,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,odeset('RelTol',1e-13,'AbsTol',1e-14));hold=0;gmin=inf;
   for ii=1:numel(tt)
    xx=X(ii,:)';[zz,ok]=orbit_chart32(orbit_rot32(xx,p,phi+w*tt(ii)),c);ratio=cellfun(@(ix)norm(zz(ix)),b.ix)'./max(b.k*s,realmin);hold=max(hold,max(ratio));of=o;of.planeMode='CLOSEST';pl=makeplanes(xx,P,G,parts,of);gmin=min(gmin,min(gaps(xx,zeros(6,1),u,P,G,pl,of)));bad=bad||~ok;
   end
   phi=phi+w*H;x=X(end,:)';[zn,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);sn=norm(c.C*zn);bad=bad||~ok||sn>ub+1e-9||sn>b.R+1e-9||gmin<-1e-8||hold>1+1e-4;
   rows(end+1,:)={sc{j,1},H,k,step,s/b.R,ub/b.R,sn/b.R,hold,gmin,rt,al,norm(u-nom),u(1),norm(u(2:4))};
  end
 end
end
r=struct('passed',~bad,'scope','REV033 blockwise full-chart ZOH invariant tube: analytic embedding and polynomial remainders, padded matrix integral, first-exit and endpoint contraction, all-phase physical constraints. Nonpredictive analytic witness; no general entry proof, directed rounding or WCET. ODE is a numerical audit.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Direction','Step','InitialRatio','EndpointUpperRatio','ODEEndpointRatio','ODEMaxBlockRatio','ODEPhysicalMin','OnlineMs','NominalFraction','InputCorrection','Thrust','TorqueNorm'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','Speed','OldRadius','NewRadius','RadiusRatio','OldPositionOuter','NewPositionOuter','ChartInner','RhoBound','PhysicalReserve','OfflineMs','MaxAmbientError'}));
end

function [member,s,upper,core]=orbit_pre_member33(z,c,b)
% Analytic inner approximation of the one-step predecessor of core.
% Union with core is invariant under the SAME sampled linear feedback.
s=norm(c.C*z);core=s<=b.R;upper=norm(c.C*b.Fcl*z)+b.extGe*s*s;
member=core||(s<=b.extR&&upper<=b.R);
end

function r=orbit_pre_test33(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;
sc={'sphere',[0;0;2],1.6,.7,obs([0;0;2],.4);'ellipsoid',[0;0;2],2.2,.9,ell25([0;0;2],[.35;.8;.45],[45;25]);'two',[0;0;2.3],2.4,1.05,[ell25([0;0;2.2],[.5;.7;.4],[90;35]),obs([4;0;3],.35)]};
rows=cell(0,15);plans=cell(0,9);bad=false;
for j=1:size(sc,1)
 p=sc{j,2};rad=sc{j,3};w=sc{j,4};parts=sc{j,5};c=orbit_funnel32(p,rad,w,P,H,parts,o,G);b=orbit_block33(c,p,rad,w,P,H,parts,o,G);Ci=c.C\eye(16);[~,S,V]=svd(c.C*b.Fcl*Ci);sv=diag(S);cnt=0;largest=0;
 for k=1:16
  % Radius of the directional predecessor from quadratic inequality.
  limit=min(b.extR,2*b.R/(sv(k)+sqrt(sv(k)^2+4*b.extGe*b.R)));s0=.99*limit;
  if s0<=b.R,continue;end;cnt=cnt+1;largest=max(largest,s0/b.R);
  phi=.29*k;z=Ci*V(:,k)*s0;x=orbit_world32(orbit_embed32(z,c),p,phi);
  for step=1:10
   tm=tic;[z,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);[member,s,ub,core]=orbit_pre_member33(z,c,b);
   % Same feedback in both domains; no planned sequence or switch of law.
   u=c.u0+c.K*z;if core,ub=(c.rho+b.ge*s)*s;end;rt=1000*toc(tm);
   bad=bad||~ok||~member||ub>b.R||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);
   [tt,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,odeset('RelTol',1e-13,'AbsTol',1e-14));gmin=inf;hold=0;
   for ii=1:numel(tt)
    xx=X(ii,:)';[zz,ok]=orbit_chart32(orbit_rot32(xx,p,phi+w*tt(ii)),c);hold=max(hold,max(cellfun(@(ix)norm(zz(ix)),b.ix)'./max(b.k*s,realmin)));of=o;of.planeMode='CLOSEST';pl=makeplanes(xx,P,G,parts,of);gmin=min(gmin,min(gaps(xx,zeros(6,1),u,P,G,pl,of)));bad=bad||~ok;
   end
   phi=phi+w*H;x=X(end,:)';[zn,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);sn=norm(c.C*zn);bad=bad||~ok||sn>ub+1e-9||sn>b.R+1e-9||gmin<-1e-8||hold>1+1e-4;
   rows(end+1,:)={sc{j,1},H,k,step,sv(k),s/b.R,core,member,ub/b.R,sn/b.R,hold,gmin,rt,u(1),norm(u(2:4))};
  end
 end
 plans(end+1,:)={sc{j,1},H,rad*w,b.R,b.extR,b.extR/b.R,cnt,largest,b.extPhys};
 bad=bad||cnt==0;
end
r=struct('passed',~bad,'scope','REV033 analytic one-step predecessor union with invariant core, exact nonlinear ZOH model and all-phase physical constraints. Same held feedback throughout; no online prediction or optimization. Directional coverage, not full maximal predecessor or general flight recovery.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Direction','Step','LinearSingularValue','InitialRatio','CoreMember','UnionMember','EndpointUpperRatio','ODEEndpointRatio','ODEMaxBlockRatio','ODEPhysicalMin','OnlineMs','Thrust','TorqueNorm'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','Speed','CoreRadius','HoldDomainRadius','HoldDomainRatio','OutsideDirections','LargestTestRatio','PhysicalReserve'}));
end

function r=translating_coverage33(P,H)
% Constant yaw and velocity reference, exact Galilean symmetry. The full
% 16D block chart is retained; reference p and v are selected only offline.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;none=struct([]);p0=[0;0;2];
c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);D=kernel_data32();sc=active_cases26();rows=cell(0,13);
for k=1:size(D,1)
 id=D(k,1);x=D(k,4:22)';parts=sc{id,3};phi=2*atan2(x(4),x(1));E=rot3_32(phi);p=x(8:10);base=orbit_rot32(x,p-E*c.x0(8:10),phi);[z0,ok0]=orbit_chart32(base,c);
 % Actual velocity, metric-optimal velocity, joint reference p/v.
 J=c.C(:,10:12);v=J\(c.C*z0);J2=c.C(:,7:12);a=J2\(c.C*z0);W=[zeros(3,2),a(1:3);base(11:13),v,a(4:6)];W(6,:)=max(0,W(6,:));
 for j=1:3
  tm=tic;pr=p+E*W(1:3,j);vr=E*W(4:6,j);y=orbit_rot32(x,pr-E*c.x0(8:10),phi);y(11:13)=y(11:13)-W(4:6,j);[z,ok]=orbit_chart32(y,c);[member,s,ub,core]=orbit_pre_member33(z,c,b);
  [~,gap,pk]=ray_planes32(pr,vr,P,G,parts,o);dx=b.extDx;if core,dx=b.dx;end
  geom=gap-dx(3)-P.cableL*dx(5);m=ok0&&ok&&member&&pk&&geom>=0;
  rows(end+1,:)={sc{id,1},D(k,2),D(k,3),H,j,s/b.R,core,member,gap,geom,m,norm(vr),1000*toc(tm)};
 end
end
r=struct('passed',true,'scope','REV033 logged-state coverage of larger full-chart translating invariant family and analytic one-step predecessor. Reference yaw/position/velocity chosen offline; retained ray planes satisfy nondecreasing reference support and full block geometry budget. Finite proposals only; nonmembership not physical impossibility. No general entry proof.','cases',cell2table(rows,'VariableNames',{'Case','SnapshotType','Time','Dt','Proposal','MetricRatio','CoreMember','MotionMember','RayGap','GeometryReserve','JointMember','ReferenceSpeed','Ms'}));
end

function a=layer_bank34(c,b,H)
% Explicit robust predecessor layers for the SAME feedback, with fixed
% nonlinear error budget e=g_ext*r^2 valid on each certified hold domain.
% Powers/induced norms are computed offline. No optimization or ODE online.
N=32;M=c.C*b.Fcl/c.C;F=expm([c.A c.B;zeros(4,20)]*H);
a=struct('N',N,'M',M,'BdC',c.C*F(1:16,17:20),'pow',zeros(16,16,N+1),'pn',zeros(N+1,1),'sum',zeros(N+1,1),'caps',b.R*exp(linspace(0,log(b.extR/b.R),48)));
a.caps(end)=b.extR;a.pow(:,:,1)=eye(16);a.pn(1)=1;
for j=1:N
 a.pow(:,:,j+1)=M*a.pow(:,:,j);a.pn(j+1)=norm(a.pow(:,:,j+1),2);a.sum(j+1)=a.sum(j)+a.pn(j);
end
end

function [sl,lim]=layer_slack34(y,n,cap,a,b)
% Layer 0 = invariant core. For n>0, exact robust shift of all rows:
% ||M^j y||+eps*S_j <= cap (j<n), <= R (j=n).
assert(n>=0&&n<=a.N&&n==round(n));
if n==0,lim=b.R;sl=b.R-norm(y);return;end
lim=[cap*ones(n,1);b.R]-b.extGe*cap^2*a.sum(1:n+1);
sl=lim;
for j=0:n,sl(j+1)=sl(j+1)-norm(a.pow(:,:,j+1)*y);end
end

function [r,cap,n]=layer_radius34(d,a,b)
% Offline radial scan of all horizons and all pre-certified hold caps.
% Every reported radius is an inner certificate, not maximal viability.
assert(abs(norm(d)-1)<1e-8);r=b.R;cap=b.R;n=0;nd=zeros(a.N+1,1);
for j=0:a.N,nd(j+1)=norm(a.pow(:,:,j+1)*d);end
for m=1:a.N
 for t=a.caps
  lim=[t*ones(m,1);b.R]-b.extGe*t^2*a.sum(1:m+1);
  if any(lim<=0),continue;end
  r0=min(lim./max(nd(1:m+1),realmin));
  if r0>r,r=r0;cap=t;n=m;end
 end
end
end

function [u,alpha,ok,postReserve]=layer_filter34(z,nom,n,cap,a,b,c)
% Retained layer index/cap is an auxiliary certificate, not a planned
% future input sequence. Every member has the feedback witness alpha=0.
% Allow additional nominal-directed input iff BOTH hold and next layer
% sufficient conditions hold. Each input is 4-component actual ZOH.
y=c.C*z;s=norm(y);[sl,~]=layer_slack34(y,n,cap,a,b);
u=c.u0+c.K*z;alpha=0;ok=all(sl>=0);postReserve=-inf;
if ~ok,return;end
if n==0
 [u,ub,alpha]=orbit_block_filter33(z,nom,c,b);postReserve=b.R-ub;ok=postReserve>=0&&all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1]);return
end
nom=min([20;1;1;1],max([0;-1;-1;-1],nom));d=nom-u;nd=norm(d);ac=1;act=abs(d)>0;
% Physical input cap and first-exit inequalities. ext coefficients valid
% for all s<=cap<=extR. Nonlinearity bound holds for all allowed alpha.
if any(act),ac=min(ac,min(.5*max(0,b.kg(act)*s-abs(u(act)-c.u0(act)))./abs(d(act))));end
if nd>0,ac=min([ac;.5*max(0,(b.k-b.lin)*s-b.extGb*s^2)./max(b.Gu(1:6)*nd,realmin)]);end
% For next layer n-1, all errors from previous stages are pre-budgeted.
% Use actual s^2 bound on THIS transition rather than cap^2 where useful.
lim=[cap*ones(n-1,1);b.R]-b.extGe*cap^2*a.sum(1:n);
reserve=zeros(n,1);gain=reserve;
for j=0:n-1
 reserve(j+1)=lim(j+1)-norm(a.pow(:,:,j+2)*y)-a.pn(j+1)*b.extGe*s^2;
 gain(j+1)=norm(a.pow(:,:,j+1)*a.BdC*d);
end
ok=all(reserve>=-1e-13);if ~ok,return;end
active=gain>0;if any(active),ac=min(ac,min(.5*max(0,reserve(active))./gain(active)));end
alpha=max(0,min(1,ac));u=u+alpha*d;postReserve=min(reserve-alpha*gain);
ok=postReserve>=0&&all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1]);
end

function r=orbit_layers34(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;
sc={'sphere',[0;0;2],1.6,.7,obs([0;0;2],.4);'ellipsoid',[0;0;2],2.2,.9,ell25([0;0;2],[.35;.8;.45],[45;25]);'two',[0;0;2.3],2.4,1.05,[ell25([0;0;2.2],[.5;.7;.4],[90;35]),obs([4;0;3],.35)]};
rows=cell(0,17);plans=cell(0,11);bad=false;
for j=1:size(sc,1)
 p=sc{j,2};rad=sc{j,3};w=sc{j,4};parts=sc{j,5};tm=tic;c=orbit_funnel32(p,rad,w,P,H,parts,o,G);b=orbit_block33(c,p,rad,w,P,H,parts,o,G);a=layer_bank34(c,b,H);setup=1000*toc(tm);
 % SVD directions of several powers: not just one-step axes. Add opposite
 % signs and deterministic generic directions for real nonlinear ODE audit.
 dirs=eye(16);for m=[1 2 4 8 16 32],[~,~,V]=svd(a.pow(:,:,m+1));dirs=[dirs,V(:,end-1:end)];end
 dirs=[dirs,-dirs];cnt=0;best=0;bn=0;bc=0;maxms=0;maxal=0;
 for k=1:size(dirs,2)
  [rr,cap,n]=layer_radius34(dirs(:,k),a,b);if .98*rr<=b.R,continue;end
  cnt=cnt+1;if rr>best,best=rr;bn=n;bc=cap;end
  z=c.C\(.98*rr*dirs(:,k));phi=.13*k;x=orbit_world32(orbit_embed32(z,c),p,phi);initn=n;
  for step=1:initn+6
   tm=tic;[z,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);s=norm(c.C*z);sl=layer_slack34(c.C*z,n,cap,a,b);
   nom=c.u0+c.K*z;if mod(step,2)==0,nom=nom+[.4;.1;-.2;.1];end
   [u,al,valid,pr]=layer_filter34(z,nom,n,cap,a,b,c);rt=1000*toc(tm);maxms=max(maxms,rt);maxal=max(maxal,al);
   if ~ok||~valid||min(sl)<0,bad=true;break;end
   [tt,X]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,9),x,odeset('RelTol',1e-13,'AbsTol',1e-14));hold=0;gmin=inf;
   for ii=1:numel(tt)
    xx=X(ii,:)';[zz,ok]=orbit_chart32(orbit_rot32(xx,p,phi+w*tt(ii)),c);hold=max(hold,max(cellfun(@(ix)norm(zz(ix)),b.ix)'./max(b.k*s,realmin)));of=o;of.planeMode='CLOSEST';pl=makeplanes(xx,P,G,parts,of);gmin=min(gmin,min(gaps(xx,zeros(6,1),u,P,G,pl,of)));bad=bad||~ok;
   end
   phi=phi+w*H;x=X(end,:)';[zn,ok]=orbit_chart32(orbit_rot32(x,p,phi),c);next=max(0,n-1);sl2=layer_slack34(c.C*zn,next,cap,a,b);sn=norm(c.C*zn);
   bad=bad||~ok||min(sl2)<-1e-9||hold>1+1e-4||gmin<-1e-8;
   rows(end+1,:)={sc{j,1},H,k,step,n,cap/b.R,s/b.R,min(sl)/b.R,pr/b.R,sn/b.R,min(sl2)/b.R,hold,gmin,rt,al,norm(u-nom),norm(u-(c.u0+c.K*z))};
   n=next;
  end
 end
 plans(end+1,:)={sc{j,1},H,rad*w,b.R,b.extR/b.R,cnt,best/b.R,bn,bc/b.R,setup,maxms};bad=bad||cnt==0;
end
r=struct('passed',~bad,'scope','REV034 finite robust predecessor layers using cached matrix powers and uniform nonlinear error budget, exact nonlinear ZOH hold and all-phase physical certificate from REV033. Same feedback law throughout with optional certified nominal correction; every layer shifts into next smaller index. No online trajectory or input-sequence optimization. Small directional sets, not general recovery; real arithmetic, no WCET. ODE audit only.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Direction','Step','Layer','CapRatio','InitialRatio','InitialReserveRatio','PostBoundReserveRatio','ODEEndpointRatio','ODENextReserveRatio','ODEMaxBlockRatio','ODEPhysicalMin','OnlineMs','NominalFraction','InputCorrection','WitnessDeviation'}),'planCases',cell2table(plans,'VariableNames',{'Case','Dt','Speed','CoreRadius','HoldDomainRatio','OutsideDirections','BestCertifiedRadiusRatio','BestLayer','BestCapRatio','OfflineMs','MaxOnlineMs'}));
end

function [pl,d,valid,flags,ms]=ray_soc34(p,v,P,G,parts,o,sopt)
% Offline maximum-margin ray separation. n'*v>=0 for all future time;
% reference capsule is both endpoints. Retain finite-bank feasible plane.
% Solver is a candidate generator; the evaluated exact support is the
% certificate, not a solver exit flag or claimed certified optimum.
tm=tic;[pl,d,valid]=ray_planes32(p,v,P,G,parts,o);flags=zeros(3*numel(parts),1);ev=zeros(3,1);if norm(v)>0,ev=v/norm(v);end
for j=1:numel(parts)
 a=parts(j);A=diag(plane_axes31(a))*a.R';q=p+[0;0;P.cableL];ctr=a.center(:);
 for k=1:3
  i=3*(j-1)+k;if k==1,V=q-ctr;rr=G.droneSafetyRadius;elseif k==2,V=[q p]-ctr;rr=G.cableSafetyRadius;else,V=p-ctr;rr=G.loadSafetyRadius;end
  ss(1)=secondordercone([A zeros(3,2)],zeros(3,1),[0;0;0;1;0],0);ss(2)=secondordercone([eye(3) zeros(3,2)],zeros(3,1),zeros(5,1),-1);
  AA=[-V' ones(size(V,2),2);-ev' 0 0];bb=[-rr*ones(size(V,2),1);0];
  [y,~,flag]=coneprog([0;0;0;0;-1],ss,AA,bb,[],[],[-ones(3,1);0;-inf],[ones(3,1);inf;inf],sopt);flags(i)=flag;
  if flag<=0||isempty(y)||norm(y(1:3))<1e-10,continue;end
  n=y(1:3)/norm(y(1:3));if norm(ev)>0,n=n+max(0,-ev'*n+1e-12)*ev;n=n/norm(n);end
  old=pl(i).n;g=min(V'*n)-rr-norm(A*n);go=min(V'*old)-rr-norm(A*old);
  if v'*n>=0&&(v'*old<0||g>=go),pl(i).n=n;pl(i).support=norm(A*n);end
 end
end
valid=all(v(:)'*[pl.n]>=0);d=ray_gap32(p,P,G,pl);ms=1000*toc(tm);
end

function r=layer_coverage34(P,H)
% Actual 48 REV031 snapshots, identical three reference proposals as REV033.
% Full-chart moving reference and all future ray geometry, including ground.
% New exact-support SOCP candidate vs finite ray bank, offline only.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;none=struct([]);p0=[0;0;2];sopt=optimoptions('coneprog','Display','none');
c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);a=layer_bank34(c,b,H);D=kernel_data32();sc=active_cases26();rows=cell(0,19);bad=false;
for k=1:size(D,1)
 id=D(k,1);x=D(k,4:22)';parts=sc{id,3};phi=2*atan2(x(4),x(1));E=rot3_32(phi);p=x(8:10);base=orbit_rot32(x,p-E*c.x0(8:10),phi);[z0,ok0]=orbit_chart32(base,c);
 J=c.C(:,10:12);v=J\(c.C*z0);J2=c.C(:,7:12);aa=J2\(c.C*z0);W=[zeros(3,2),aa(1:3);base(11:13),v,aa(4:6)];W(6,:)=max(0,W(6,:));
 for j=1:3
  tm=tic;pr=p+E*W(1:3,j);vr=E*W(4:6,j);y=orbit_rot32(x,pr-E*c.x0(8:10),phi);y(11:13)=y(11:13)-W(4:6,j);[z,ok]=orbit_chart32(y,c);[m0,s,~,core]=orbit_pre_member33(z,c,b);
  if s==0,rr=b.R;cap=b.R;n=0;else,[rr,cap,n]=layer_radius34(c.C*z/s,a,b);end
  % Preserve prior one-step certificate even if fixed-budget layer is tighter.
  multi=s<=rr;member=m0||multi;[~,gap,pk]=ray_planes32(pr,vr,P,G,parts,o);[~,gs,ps,flag,ms]=ray_soc34(pr,vr,P,G,parts,o,sopt);
  dx=b.extDx;if core,dx=b.dx;end;budget=dx(3)+P.cableL*dx(5);oldJoint=ok0&&ok&&m0&&pk&&gap>=budget;newJoint=ok0&&ok&&member&&ps&&gs>=budget;
  bad=bad||(pk&&ps&&gs<gap-1e-9)||(oldJoint&&~newJoint);
  rows(end+1,:)={sc{id,1},D(k,2),D(k,3),H,j,s/b.R,rr/b.R,core,m0,multi,member,n,cap/b.R,gap,gs,oldJoint,newJoint,ms,sum(flag>0)};
 end
end
r=struct('passed',~bad,'scope','REV034 actual 48 logged flight states, same finite reference proposals, extended robust layers plus previous predecessor; offline ray SOCP candidates with rechecked exact oriented supports, nondecreasing reference gap, full-state hold geometry budget. Coverage is not proof of general recoverability. No online SOCP, no claim of maximal ray gap without dual certificate.','cases',cell2table(rows,'VariableNames',{'Case','SnapshotType','Time','Dt','Proposal','MetricRatio','DirectionalRadiusRatio','CoreMember','OldMotionMember','LayerMember','UnionMotionMember','Layer','CapRatio','OldRayGap','SOCPRayGap','OldJointMember','NewJointMember','OfflineRayMs','SOCPPositiveExitCount'}));
end

function [ok,ratio,gap,pr,z]=capture_terminal34(x,rad,c,b,P,G,parts,o,pr)
% Fixed translated hover core after capture, exact linear chart extraction.
% Robust terminal inclusion for every physical state in the endpoint ball.
if isempty(pr)
 pr=x(8:10);y=orbit_rot32(x,pr-c.x0(8:10),0);z=orbit_chart32(y,c);
 pr=pr+c.C(:,7:9)\(c.C*z);
end
y=orbit_rot32(x,pr-c.x0(8:10),0);[z,chartOK]=orbit_chart32(y,c);
ia={1:4,5:7,8:10,11:13,14:16,17:19};upper=norm(c.C*z);
for j=1:6,upper=upper+norm(c.C*c.Lm(:,ia{j}),2)*rad(j);end
ratio=upper/b.R;[~,g,planeOK]=ray_planes32(pr,zeros(3,1),P,G,parts,o);gap=g-b.dx(3)-P.cableL*b.dx(5);
% The certificate c has identity hover reference attitude and q=-e3.
% The hemisphere checks are robust against the endpoint uncertainty.
ok=chartOK&&x(1)>rad(1)&&-x(16)>rad(5)&&ratio<=1&&planeOK&&gap>o.margin;
end

function [U,xf,it,numOK]=capture_proposal34(x,P,H,N,c,Z,F)
% Offline proposal only: terminal position FREE, all 13 other physical
% chart coordinates targeted at zero; full input box, nonlinear shooting.
% Not a completeness claim or safety constraint on future inputs.
S=[20;1;1;1];base=c.u0./S;lo=repmat([0;-1;-1;-1]-base,N,1);hi=repmat(ones(4,1)-base,N,1);v=zeros(4*N,1);Fi=pinv(F);p=x(8:10);target=-Z*(c.Ad^N)*chart(x,p);xf=x;numOK=true;
for it=1:8
 v=min(hi,max(lo,v+Fi*target));U=S.*(reshape(v,4,N)+base);[xf,numOK]=flow_plan18(x,U,P,H);if ~numOK,return;end
 target=-Z*chart(xf,p);if norm(target)<1e-7,break;end
end
end

function [ok,xc,rr,pm,done]=capture_chain34(x,U,P,H,parts,o,rad)
% Each edge is a uniform interval proof for ALL physical states in the
% start ball. Store the exact output enclosure as the next node, not a
% numerically simulated state with the uncertainty reset.
N=size(U,2);xc=nan(19,N+1);rr=nan(6,N+1);xc(:,1)=x;rr(:,1)=rad;ok=true;pm=inf;done=0;
for j=1:N
 t=taylor_tube19(xc(:,j),U(:,j),P,H,parts,o,rr(:,j));pm=min(pm,t.physical);
 if ~t.valid||~t.passed,ok=false;return;end
 xc(:,j+1)=t.endCenter;rr(:,j+1)=t.endRadius;done=j;
end
end

function r=logged_capture34(P,H)
% Practical coverage challenge: actual REV031 flight states, not backwards
% generated states. Offline finite capture graph is an ADDITIONAL option,
% separate from the nonpredictive robust layer method. No production edits.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;none=struct([]);p0=[0;0;2];c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);cc=improved_local_set(P,H,p0);assert(cc.passed);
D=kernel_data32();sc=active_cases26();ids=[1 2 4 5 13 22];durations=[1.5 2];rows=cell(0,19);audit=cell(0,11);diagnostics=cell(0,9);graphs={};bad=false;
for d=durations
 N=max(8,ceil(d/H));[Z,F]=plan_linear_map18(cc,N);
 for i=ids
  id=D(i,1);x=D(i,4:22)';parts=sc{id,3};tm=tic;[U,xf,it,nok]=capture_proposal34(x,P,H,N,cc,Z,F);proposalMs=1000*toc(tm);
  [ini,ir]=capture_terminal34(x,zeros(6,1),c,b,P,G,parts,o,[]);nr=inf;ng=-inf;nt=false;
  if nok,[nt,nr,ng]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);end
  % Numerical gate is diagnostic only. A candidate may be missed; no
  % claim of infeasibility if the shooting proposal or interval test fails.
  tries=0;accepted=false;tr=NaN;tg=NaN;pm=NaN;done=0;sub=0;ert=NaN;ra=NaN;certMs=0;status='NUMERIC_TERMINAL_NOT_CAPTURED';
  if nt
   for sub=[24 80]
    tries=tries+1;oo=o;oo.substeps=sub;tm=tic;rad0=1e-10*ones(6,1);[ok,X,R,pm,done]=capture_chain34(x,U,P,H,parts,oo,rad0);certMs=certMs+1000*toc(tm);status='INTERVAL_REJECTED';
    if ok
     [term,tr,tg,pr]=capture_terminal34(X(:,end),R(:,end),c,b,P,G,parts,o,[]);ert=max(blocknorm(xf-X(:,end))-R(:,end));ra=norm(R(:,end));bad=bad||ert>1e-7;status='TERMINAL_ENCLOSURE_TOO_WIDE';
     if term,accepted=true;status='CERTIFIED_GRAPH';break;end
    end
   end
  end
  if accepted
   % Online membership+stored edge input only; fixed p terminal feedback.
   % Numerical audit from original state and a small physical perturbation.
   gr=struct('case',sc{id,1},'snapshot',i,'H',H,'X',X,'R',R,'U',U,'terminalPosition',pr,'terminalRadius',b.R,'parts',parts,'P',P);graphs{end+1}=gr;
   for a=1:2
    xx=x;if a==2,xx(8)=xx(8)+.25*R(3,1);xx(12)=xx(12)-.25*R(4,1);end
    for j=1:N+6
     tm=tic;if j<=N
      res=min(R(:,j)-blocknorm(xx-X(:,j)));u=U(:,j);valid=res>=-1e-9; % ODE audit tolerance ONLY
     else
      [zz,chartOK]=orbit_chart32(orbit_rot32(xx,pr-c.x0(8:10),0),c);res=b.R-norm(c.C*zz);valid=chartOK&&res>=0;u=c.u0+c.K*zz;
     end
     ms=1000*toc(tm);if ~valid,bad=true;break;end
     [~,YY]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gg=inf;
     for h=1:size(YY,1),yy=YY(h,:)';pl=makeplanes(yy,P,G,parts,o);gg=min(gg,min(gaps(yy,zeros(6,1),u,P,G,pl,o)));end
     xx=YY(end,:)';if j<=N,post=min(R(:,j+1)-blocknorm(xx-X(:,j+1)));else,[zz,chartOK]=orbit_chart32(orbit_rot32(xx,pr-c.x0(8:10),0),c);post=b.R-norm(c.C*zz);bad=bad||~chartOK;end
     bad=bad||post<-1e-7||gg<-1e-7||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);audit(end+1,:)={sc{id,1},i,H,N,a,j,res,post,gg,ms,norm(u-c.u0)};
    end
   end
  end
  rows(end+1,:)={sc{id,1},i,D(i,2),D(i,3),H,N,ini,ir,it,nr,ng,nt,tries,sub,done,tr,tg,accepted,status};
  % Detailed certificate diagnostic even when no graph is accepted.
  diagRows={sc{id,1},i,H,N,proposalMs,certMs,pm,ra,ert};
  diagnostics(end+1,:)=diagRows;
 end
end
r=struct('passed',~bad,'scope','REV034 actual logged approach/swing snapshots: full-box offline shooting proposals, robust one-hold state-ball graph edges, terminal translated invariant core. Graph plus core is invariant only if every edge and terminal containment certified. ODE audit tolerance not part of mathematical acceptance. No online optimization; no completeness, general recovery, directed rounding or WCET. PASS_CHECK may include zero accepted graphs.','cases',cell2table(rows,'VariableNames',{'Case','Snapshot','SnapshotType','Time','Dt','HorizonSteps','InitialCore','InitialRatio','Iterations','NumericalTerminalRatio','NumericalTerminalGeometry','NumericalTerminalMember','CertificateAttempts','Substeps','CertifiedEdges','TerminalUpperRatio','TerminalGeometry','GraphAccepted','Status'}),'planCases',cell2table(diagnostics,'VariableNames',{'Case','Snapshot','Dt','HorizonSteps','ProposalMs','CertificateMs','IntervalMin','EndRadiusNorm','NumericEndExcess'}),'audit',cell2table(audit,'VariableNames',{'Case','Snapshot','Dt','HorizonSteps','Audit','Step','StartReserve','PostReserve','ODEMin','OnlineMs','InputDeviation'}),'graphs',{graphs});
end

function y=admul35(a,b)
% interval first-order automatic differentiation, row 1 value, rows 2:end derivatives
n=size(a,1);y=zeros(n,2);y(1,:)=i18mul(a(1,:),b(1,:));
for k=2:n,y(k,:)=i18mul(a(k,:),b(1,:))+i18mul(a(1,:),b(k,:));end
end
function y=addot35(a,b)
y=zeros(24,2);for k=1:numel(a),y=y+admul35(a{k},b{k});end
end
function y=adcross35(a,b)
y=cell(3,1);for j=1:3,k=mod(j,3)+1;l=mod(j+1,3)+1;y{j}=admul35(a{k},b{l})+i18scale(admul35(a{l},b{k}),-1);end
end
function [L,U]=jac_interval35(x,rad,u,ur,P)
% Jacobian of the original polynomial extension on an entire convex box.
% Physical manifold is NOT approximated by this box: it encloses the line
% segments used by the mean-value theorem between exact physical states.
r=[repelem(rad(:),[4;3;3;3;3;3]);ur(:)];v=[x(:);u(:)];a=cell(23,1);
for j=1:23,a{j}=zeros(24,2);a{j}(1,:)=[v(j)-r(j),v(j)+r(j)];a{j}(j+1,:)=1;end
Q=a(1:4);w=a(5:7);q=a(14:16);wc=a(17:19);T=a{20};J=P.J(:);ell=P.m*P.cableL;M=P.m+P.mL;
b=cell(3,1);b{1}=2*(admul35(Q{2},Q{4})+admul35(Q{1},Q{3}));b{2}=2*(admul35(Q{3},Q{4})+i18scale(admul35(Q{1},Q{2}),-1));b{3}=admul35(Q{1},Q{1})+admul35(Q{4},Q{4})+i18scale(admul35(Q{2},Q{2})+admul35(Q{3},Q{3}),-1);
F=cellfun(@(z)admul35(T,z),b,'UniformOutput',false);qd=adcross35(wc,q);S=addot35(q,F)+i18scale(addot35(qd,qd),-ell);Jw=cell(3,1);for j=1:3,Jw{j}=J(j)*w{j};end
cr=adcross35(Q(2:4),w);gy=adcross35(w,Jw);cq=adcross35(q,F);f=cell(19,1);f{1}=i18scale(addot35(Q(2:4),w),-.5);
for j=1:3
 f{j+1}=.5*(admul35(Q{1},w{j})+cr{j});f{j+4}=i18scale(a{20+j}+i18scale(gy{j},-1),1/J(j));f{j+7}=a{j+10};f{j+10}=admul35(S,q{j})/M;f{j+13}=qd{j};f{j+16}=i18scale(cq{j},-1/ell);
end
L=zeros(23);U=L;for j=1:19,L(j,:)=f{j}(2:end,1)';U(j,:)=f{j}(2:end,2)';end
end
function [F,E]=hold_map35(tr,x,u,P,H,dr,du)
% Exact difference ODE on augmented [delta x;delta u], delta u constant.
% For any measurable J in interval, Peano-Baker series gives a componentwise
% error bound exp((abs(A)+D)h)-exp(abs(A)h). Compute difference via block
% exponential (no cancellation of the two exponentials). Signed midpoint
% matrices multiply before taking absolute values; do not replace their
% dynamics by a long-horizon positive comparison matrix.
F=eye(23);E=zeros(23);N=size(tr.traceX,2);h=H/N;
for k=1:N
 [lo,hi]=jac_interval35(tr.traceX(:,k),tr.traceR(:,k)+dr,u,du,P);A=(lo+hi)/2;D=max(abs(hi-A),abs(lo-A));Z=abs(A);B=expm([Z+D D;zeros(23) Z]*h);W=max(0,B(1:23,24:46));C=expm(A*h);
 E=abs(C)*E+W*(abs(F)+E);F=C*F;
end
F=F(1:19,:);E=E(1:19,:);
end
function y=physical_center35(x)
y=x(:);y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));q=y(14:16);y(17:19)=y(17:19)-q*(q'*y(17:19));
end
function [a,status]=feedback_compile35(x,U,P,H,parts,o,c,b,domain,ucap,varargin)
% All expensive work is offline. Uniform state/input perturbation domain
% bounds all pairs of physical exact trajectories in each hold.
N=size(U,2);Ggeo=CBF_COMMON_GEOMETRY(P);lo=[0;-1;-1;-1];hi=[20;1;1;1];
ix={1:4,5:7,8:10,11:13,14:16,17:19};a=struct('valid',false,'N',N,'X',zeros(19,N+1),'U',U,'loc',zeros(6,N),'F',zeros(19,23,N),'E',zeros(19,23,N),'r',nan(1,N+1),'C',zeros(19,19,N+1),'K',zeros(4,19,N),'gain',nan(1,N),'beta',nan(1,N),'err',nan(1,N),'cap',zeros(4,N),'phys',inf,'P',P,'H',H,'parts',parts,'domain',domain,'ucap',ucap,'o',o);a.X(:,1)=physical_center35(x);status='HOLD_REJECT';
for j=1:N
 u=U(:,j);cap=min([ucap*ones(4,1),u-lo,hi-u],[],2);if any(cap<=0),status='NO_INPUT_RESERVE';return;end;a.cap(:,j)=cap;
 if isempty(varargin)
  tr=taylor_tube19(a.X(:,j),u,P,H,parts,o,zeros(6,1),true);
 else
  cache=varargin{1};assert(cache.valid&&cache.H==H&&isequal(cache.U,U)&&isequal(cache.P,P)&&isequal(cache.parts,parts)&&isequal(cache.o,o)&&isequal(cache.X(:,j),a.X(:,j)),'CBFMethod:NominalCacheContext');tr=cache.trace{j};
 end
 if ~tr.valid||~tr.passed,return;end
 [Ep,Gp]=compare_input20(a.X(:,j),P,H,domain);dr=Ep*(domain*ones(6,1))+Gp*cap;
 % Uniform physical proof for every member of domain and input cap.
 pm=inf;for k=1:size(tr.traceX,2)
  gg=gaps(tr.traceX(:,k),tr.traceR(:,k)+dr,u,P,Ggeo,tr.planes,o);gg(end)=gg(end)-P.mL/(P.m+P.mL)*cap(1);pm=min(pm,min(gg));
 end
 gg=gaps(tr.endCenter,tr.endRadius+dr,u,P,Ggeo,tr.planes,o);gg(end)=gg(end)-P.mL/(P.m+P.mL)*cap(1);pm=min(pm,min(gg));a.phys=min(a.phys,pm);if pm<o.margin,return;end
 [a.F(:,:,j),a.E(:,:,j)]=hold_map35(tr,a.X(:,j),u,P,H,dr,cap);a.X(:,j+1)=physical_center35(tr.endCenter);a.loc(:,j)=tr.endRadius+blocknorm(a.X(:,j+1)-tr.endCenter);
end
% Full ambient error metric with a positive penalty on the three normal
% coordinates. Terminal inclusion into original 16D physical hover core.
[ok,~,~,pr,z]=capture_terminal34(a.X(:,end),zeros(6,1),c,b,P,Ggeo,parts,o,[]);status='TERMINAL_CENTER_REJECT';if ~ok,return;end
a.pr=pr;L=c.C*c.Lm;V=null(L);S=L'*L+V*V';a.C(:,:,N+1)=chol((S+S')/2);Ci=a.C(:,:,N+1)\eye(19);xx=a.X(:,end);
a.r(N+1)=.99*min([b.R-norm(c.C*z);xx(1)/norm(Ci(1,:));-xx(16)/norm(Ci(16,:))]);if a.r(N+1)<=0,return;end
% Backward finite-horizon Riccati is a DESIGN only. Actual acceptance is
% the robust inclusion below, independent of Riccati optimality.
status='BACKWARD_RADIUS_REJECT';Q=.01*eye(19);R=diag([.02 .2 .2 .2]);
for j=N:-1:1
 F=a.F(:,1:19,j);B=a.F(:,20:23,j);C1=a.C(:,:,j+1);S1=C1'*C1;K=-(R+B'*S1*B)\(B'*S1*F);M=F+B*K;S=Q+M'*S1*M+K'*R*K;C0=chol((S+S')/2);Ci=C0\eye(19);E=a.E(:,:,j);
 gain=norm(C1*M*Ci,2)+norm(abs(C1)*E*abs([eye(19);K]*Ci),2);
 beta=norm(C1*B,2)+norm(abs(C1)*E(:,20:23),2);err=0;
 for k=1:6,err=err+norm(C1(:,ix{k}),2)*a.loc(k,j);end
 stateGain=cellfun(@(ii)norm(Ci(ii,:),2),ix)';inputGain=vecnorm(K*Ci,2,2);
 rr=min([domain./max(stateGain,realmin);a.cap(:,j)./max(inputGain,realmin);(a.r(j+1)-err)/max(gain,realmin)]);
 if ~isfinite(rr)||rr<=0,return;end
 a.r(j)=.999*rr;a.C(:,:,j)=C0;a.K(:,:,j)=K;a.gain(j)=gain;a.beta(j)=beta;a.err(j)=err;
end
% Explicit final recheck of the universal scalar inclusion and both
% initial domain bounds at every edge. No ODE tolerance is used here.
for j=1:N
 Ci=a.C(:,:,j)\eye(19);sg=cellfun(@(ii)norm(Ci(ii,:),2),ix)';ug=vecnorm(a.K(:,:,j)*Ci,2,2);
 if a.gain(j)*a.r(j)+a.err(j)>a.r(j+1)||any(sg*a.r(j)>domain)||any(ug*a.r(j)>a.cap(:,j))||a.phys<o.margin,status='CERTIFICATE_RECHECK_REJECT';return;end
end
a.valid=true;status='CERTIFIED_FEEDBACK_FUNNEL';
end
function [u,alpha,ok,post]=feedback_select35(a,j,x,nom)
% Context and applied-edge index owned by test caller. Same policy at each
% edge. alpha=0 is an analytic witness for all physical node members.
u=[];alpha=0;ok=false;post=-inf;if ~a.valid||j<1||j>a.N||j~=floor(j),return;end
if any(~isfinite([x(:);nom(:)]))||numel(x)~=19||numel(nom)~=4,return;end
if abs(norm(x(1:4))-1)>1e-9||abs(norm(x(14:16))-1)>1e-9||abs(dot(x(14:16),x(17:19)))>1e-9,return;end
lo=[0;-1;-1;-1];hi=[20;1;1;1];d=x-a.X(:,j);s=norm(a.C(:,:,j)*d);if s>a.r(j),return;end
fb=a.K(:,:,j)*d;ub=a.U(:,j)+fb;v=min(hi,max(lo,nom))-ub;act=abs(v)>0;alpha=1;
if any(act),alpha=min(alpha,min(.99*(a.cap(act,j)-abs(fb(act)))./abs(v(act))));end
remain=a.r(j+1)-a.gain(j)*s-a.err(j);if norm(v)>0,alpha=min(alpha,.99*remain/max(a.beta(j)*norm(v),realmin));end
alpha=max(0,min(1,alpha));u=ub+alpha*v;post=a.r(j+1)-a.gain(j)*s-a.err(j)-a.beta(j)*norm(u-ub);
ok=post>=0&&all(abs(u-a.U(:,j))<=a.cap(:,j))&&all(u>=lo&u<=hi)&&all(blocknorm(d)<=a.domain);if ~ok,u=[];end
end
function r=feedback_funnel35(P,H)
% Actual logged approach snapshots, fixed held reference input proposal.
% Uniform signed variational maps + backward ellipsoid containment.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=24;none=struct([]);p0=[0;0;2];c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);cc=improved_local_set(P,H,p0);assert(cc.passed);
D=kernel_data32();sc=active_cases26();ids=[1 2 5 13 22];rows=cell(0,19);audit=cell(0,11);funnels={};bad=false;
for i=ids
 id=D(i,1);x=D(i,4:22)';parts=sc{id,3};duration=1.5;if i==22,duration=3;end;N=max(8,ceil(duration/H));[Z,F]=plan_linear_map18(cc,N);tm=tic;[U,xf,~,nok]=capture_proposal34(x,P,H,N,cc,Z,F);prop=1000*toc(tm);ratio=inf;nt=false;if nok,[nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);end
 status='NUMERIC_TERMINAL_NOT_CAPTURED';ms=0;rr=NaN;prad=NaN;velrad=NaN;inputmax=NaN;gr=NaN;inner=NaN;physical=NaN;steps=0;maxms=NaN;accepted=false;domain=.001;ucap=.005;
 if nt
  % Fixed domain alternatives chosen OFFLINE. Never search these in flight.
  tm=tic;for dom=[.001 .0001]
   domain=dom;ucap=5*dom;[a,status]=feedback_compile35(x,U,P,H,parts,o,c,b,dom,ucap);if a.valid,break;end
  end;ms=1000*toc(tm);physical=a.phys;
  if a.valid
   accepted=true;funnels{end+1}=a;rr=a.r(1);Ci=a.C(:,:,1)\eye(19);prad=rr*norm(Ci(8:10,:),2);velrad=rr*norm(Ci(11:13,:),2);gr=max(a.gain);inner=rr/norm(a.C(:,:,1),2);maxms=0;inputmax=0;
   % Audit exact physical initial state and perturbations in position,
   % velocity, and body angular velocity (do not violate manifold).
   for k=1:4
    xx=physical_center35(x);if k>1,ix=[8 11 5];e=zeros(19,1);e(ix(k-1))=1;xx=xx+.8*rr*e/norm(a.C(:,:,1)*e);end
    for j=1:N+6
     tm=tic;if j<=N
      s=norm(a.C(:,:,j)*(xx-a.X(:,j)))/a.r(j);nom=a.U(:,j)+[.1;.03;-.02;.01];[u,al,ok,post]=feedback_select35(a,j,xx,nom);
     else
      [zz,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);s=norm(c.C*zz)/b.R;[u,ub,al]=orbit_block_filter33(zz,c.u0+[.1;.03;-.02;.01],c,b);ok=ck&&s<=1&&ub<=b.R;post=b.R-ub;
     end;rt=1000*toc(tm);maxms=max(maxms,rt);if ~ok,bad=true;break;end
     if j<=N,inputmax=max(inputmax,norm(u-a.U(:,j)));end
     [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gmin=inf;
     for l=1:size(Y,1),yy=Y(l,:)';pl=makeplanes(yy,P,G,parts,o);gmin=min(gmin,min(gaps(yy,zeros(6,1),u,P,G,pl,o)));end
     xx=Y(end,:)';if j<=N,ep=norm(a.C(:,:,j+1)*(xx-a.X(:,j+1)))/a.r(j+1);else,[zz,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);ep=norm(c.C*zz)/b.R;bad=bad||~ck;end
     bad=bad||ep>1+1e-6||gmin<-1e-7||any(u<[0;-1;-1;-1])||any(u>[20;1;1;1]);steps=steps+1;audit(end+1,:)={sc{id,1},i,H,k,j,s,ep,post,gmin,rt,al};
    end
   end
  end
 end
 rows(end+1,:)={sc{id,1},i,H,N,ratio,accepted,status,domain,rr,prad,velrad,inputmax,physical,steps,maxms,gr,inner,prop,ms};
end
r=struct('passed',~bad,'scope','REV035 full ambient 19-state signed variational enclosure; robust held feedback ellipsoid transitions plus terminal physical core. Offline interval AD/Peano-Baker bounds; no future optimization online. Numerical audit only, positive initial radii not guaranteed for all proposals, no directed rounding/WCET.','cases',cell2table(rows,'VariableNames',{'Case','Snapshot','Dt','HorizonSteps','NumericTerminalRatio','Accepted','Status','HoldDomain','InitialMetricRadius','InitialPositionOuterRadius','InitialVelocityOuterRadius','MaxInputDeviation','PhysicalReserve','AuditSteps','MaxOnlineMs','MaxTransitionGain','InitialAmbientInnerRadius','ProposalMs','OfflineCompileMs'}),'audit',cell2table(audit,'VariableNames',{'Case','Snapshot','Dt','Audit','Step','InitialRatio','EndpointRatio','CertificateReserve','ODEMin','OnlineMs','NominalFraction'}),'funnels',{funnels});
end

function r=signed_map35(P,H)
% Independent point-Jacobian and exact ODE difference tests. These are
% consistency checks, not the universal proof (which is interval AD +
% mean value + Peano-Baker series). Include non-unit ambient box points.
D=kernel_data32();G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.substeps=24;rows=cell(0,8);bad=false;
for i=[1 2 5 13 22 23]
 x=physical_center35(D(i,4:22)');u=[(P.m+P.mL)*P.gravity;.03;-.02;.01];dom=.001;cap=.005*ones(4,1);tr=taylor_tube19(x,u,P,H,struct([]),o,zeros(6,1),true);assert(tr.valid);
 [Ep,Gp]=compare_input20(x,P,H,dom);dr=Ep*(dom*ones(6,1))+Gp*cap;[F,E]=hold_map35(tr,x,u,P,H,dr,cap);
 [l,h]=jac_interval35(x,zeros(6,1),u,zeros(4,1),P);J=zeros(19,23);for j=1:23,d=zeros(23,1);d(j)=1;J(:,j)=orbit_jac32(x,u,P,0,d(1:19),d(20:23));end
 je=max(max(abs(J-(l(1:19,:)+h(1:19,:))/2)));bad=bad||je>1e-10;
 [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),[0 H],x,odeset('RelTol',1e-13,'AbsTol',1e-14));y0=Y(end,:)';
 for k=1:8
  dx=randn(19,1);dx=dx*(.35*dom/max(blocknorm(dx)));xx=physical_center35(x+dx);dx=xx-x;du=cap.*(2*rand(4,1)-1);assert(max(blocknorm(dx))<=dom&&all(u+du>=[0;-1;-1;-1])&&all(u+du<=[20;1;1;1]));
  [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u+du,P),[0 H],xx,odeset('RelTol',1e-13,'AbsTol',1e-14));delta=[dx;du];err=abs(Y(end,:)'-y0-F*delta);bound=E*abs(delta);ex=max(err-bound);bad=bad||ex>1e-10;rows(end+1,:)={i,H,k,je,max(err),max(bound),ex,norm(delta)};
 end
end
r=struct('passed',~bad,'scope','REV035 interval AD point identity and signed difference-map ODE audit on actual logged states. No claim of universal validity from sampling; analytical proof in signed-map construction.','cases',cell2table(rows,'VariableNames',{'Snapshot','Dt','Trial','PointJacError','MaxMapError','MaxMapBound','MaxExcess','DeltaNorm'}));
end

function b=finite_core36(c,P,H,p,parts,o,fraction)
% Exact-model hover chart; a SINGLE held feedback at every tick. The
% finite-step proof uses an explicit Minkowski-sum union of sets, not a
% nominal trajectory, no future input optimization. Only the proof has a
% phase; the control law is independent of phase. Real arithmetic.
G=CBF_COMMON_GEOMETRY(P);x=c.x0;x(8:10)=p;u=c.u0;assert(norm(CBF_COMMON_MODEL(x,u,P),inf)<1e-10);
C=c.C;Ci=C\eye(16);Z=[c.D;c.K]*Ci;zg=vecnorm(Z,2,2);kg=vecnorm(c.K*Ci,2,2);extra=fraction*kg;
% Physical chart embedding at hover: quaternion scalar, cable normal and
% cable angular rate normal are the only second-order components.
a=norm(Ci(1:3,:),2);q=norm(Ci(13:14,:),2);d=norm(Ci(15:16,:),2);em=zeros(19,1);
em(1:4)=abs(c.x0(1:4))*a^2;em(14:16)=abs(c.x0(14:16))*q^2;em(17:19)=abs(c.x0(14:16))*2*q*d;
assert(norm(c.x0(17:19))<1e-12);
J=[c.Jx c.Ju;zeros(4,23)];FF=expm(J*H);F0=FF(1:19,:);M=C*c.Lm*F0*Z;L=C*c.Lm;
Nmax=min(500,max(1,ceil(8/H)));powers=zeros(16,16,Nmax+1);powers(:,:,1)=eye(16);mn=ones(Nmax+1,1);CL=zeros(16,19,Nmax);CL(:,:,1)=L;
for k=1:Nmax
 powers(:,:,k+1)=M*powers(:,:,k);mn(k+1)=norm(powers(:,:,k+1),2);
 if k<Nmax,CL(:,:,k+1)=M*CL(:,:,k);end
end
ix={1:4,5:7,8:10,11:13,14:16,17:19};bg=zeros(6,1);for k=1:6,bg(k)=norm(Z(ix{k},:),2);end
b=struct('valid',false,'R',0,'N',0,'dx',nan(6,1),'domain',NaN,'peak',NaN,'endGain',NaN,'physical',NaN,'extra',extra,'M',M,'L',L,'C',C,'qcoef',nan(19,1),'v',[],'rho',mn(2),'oneStepBound',NaN,'fraction',fraction,'Nmax',Nmax,'center',p);
% Fixed offline domain alternatives only; no runtime mode selection.
tr=struct('traceX',x,'traceR',zeros(6,1));pl=makeplanes(x,P,G,parts,o);
for R=[.00025 .0005 .001 .002 .004 .006 .008 .010 .012 .014 .016 .020]
 if max(a,q)*R>.5,continue;end
 rad=bg*R+blocknorm(em)*R^2;cap=(kg+extra)*R;
 if any(u-cap<[0;-1;-1;-1])||any(u+cap>[20;1;1;1]),continue;end
 % Uniform physical-pair difference bound throughout the hold. The
 % equilibrium is exact; no local integration defect to accumulate.
 [Ep,Gp]=compare_input20(x,P,H,max(rad));dr=Ep*rad+Gp*cap;
 if dr(1)>=1||dr(5)>=1,continue;end
 gap=gaps(x,dr,u,P,G,pl,o);gap(end)=gap(end)-P.mL/(P.m+P.mL)*cap(1);phys=min([gap;u-cap-[0;-1;-1;-1];[20;1;1;1]-u-cap]);if phys<=o.margin,continue;end
 [F,E]=hold_map35(tr,x,u,P,H,dr,cap);E=E+abs(F-F0);
 % For every physical chart point with s=||Cz||<=R and every
 % |w|<=extra*s: y+=M y+L e, |e|<=qcoef*s. Signed F0 preserved.
 qe=E*(zg+[em*R;extra])+abs(F0(:,1:19))*em*R+abs(F0(:,20:23))*extra;
 imp=zeros(Nmax,1);for k=1:Nmax,imp(k)=norm(abs(CL(:,:,k))*qe);end
 % Explicit upper radii v_j for the Minkowski sum B_j. The convolution
 % includes each earlier uncertainty with its OWN signed propagation.
 v=ones(Nmax+1,1);peak=1;
 for j=1:Nmax
  v(j+1)=mn(j+1)+imp(1:j)'*v(j:-1:1);
  if ~isfinite(v(j+1)),break;end
  if v(j+1)<=.999
   R0=.99*R/peak;
   if R0>b.R
    assert(all(R0*v(1:j)<=R)&&v(j+1)<1);
    b=struct('valid',true,'R',R0,'N',j,'dx',dr,'domain',R,'peak',peak,'endGain',v(j+1),'physical',phys,'extra',extra,'M',M,'L',L,'C',C,'qcoef',qe,'v',v(1:j+1),'rho',mn(2),'oneStepBound',v(2),'fraction',fraction,'Nmax',Nmax,'center',p);
   end
   % peak is nondecreasing, so later j for this same R cannot enlarge R0.
   break
  end
  peak=max(peak,v(j+1));
 end
end
end

function [u,s,ok]=finite_core_input36(x,p,c,b,nom)
% Identical law at all phases. Phase bookkeeping is an audit/certificate
% anchor, not a control mode. Allowed correction is an explicit robust
% certified box; all four components selected at once, no priority axis.
[z,ck]=orbit_chart32(orbit_rot32(x,p-c.x0(8:10),0),c);s=norm(c.C*z);ub=c.u0+c.K*z;v=nom-ub;u=ub+min(b.extra*s,max(-b.extra*s,v));
ok=b.valid&&ck&&s<=b.domain&&all(u>=[0;-1;-1;-1])&&all(u<=[20;1;1;1]);
end

function r=finite_core_test36(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;none=struct([]);p0=[0;0;2];c=orbit_funnel32(p0,1,0,P,H,none,o,G);old=orbit_block33(c,p0,1,0,P,H,none,o,G);Ci=c.C\eye(16);
sc={'sphere',[0;0;2],obs([1.6;0;2],.4);'ground_ellipsoid',[0;0;.65],ell25([1.5;.2;1.3],[.4;.6;.35],[45;25])};rows=cell(0,16);audit=cell(0,12);bad=false;certs={};
for k=1:size(sc,1)
 p=sc{k,2};parts=sc{k,3};tm=tic;b=finite_core36(c,P,H,p,parts,o,.005);compileMs=1000*toc(tm);steps=0;maxratio=NaN;maxms=NaN;maxdu=NaN;minGap=NaN;
 if b.valid
  certs{end+1}=b;maxratio=0;maxms=0;maxdu=0;minGap=inf;
  % Full physical perturbations: both signs and mixed directions. Two
  % complete certificate cycles. No reset of state or held input.
  for trial=1:4
   e=zeros(16,1);e([trial 4+trial 8+trial 12+trial])=[1;-.5;.7;-.4];z=Ci*e*(.95*b.R/norm(e));xx=orbit_world32(orbit_embed32(z,c),p-c.x0(8:10),0);
   for step=1:2*b.N
    phase=mod(step-1,b.N)+1;tm=tic;[u,s,ok]=finite_core_input36(xx,p,c,b,c.u0+[.2;.03;-.04;.02]);rt=1000*toc(tm);maxms=max(maxms,rt);
    if ~ok||s>b.R*b.v(phase)*(1+1e-7),bad=true;break;end
    z=orbit_chart32(orbit_rot32(xx,p-c.x0(8:10),0),c);y=c.C*z;maxdu=max(maxdu,norm(u-c.u0));
    [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gg=inf;
    for l=1:size(Y,1),yy=Y(l,:)';gg=min(gg,min(gaps(yy,zeros(6,1),u,P,G,makeplanes(yy,P,G,parts,o),o)));end
    xx=Y(end,:)';[zn,ck]=orbit_chart32(orbit_rot32(xx,p-c.x0(8:10),0),c);yn=c.C*zn;ep=norm(yn);err=max(abs(yn-b.M*y)-abs(b.L)*b.qcoef*s);ratio=ep/(b.R*b.v(phase+1));
    bad=bad||~ck||ratio>1+1e-6||err>1e-9||gg<-1e-7;maxratio=max(maxratio,ratio);minGap=min(minGap,gg);steps=steps+1;audit(end+1,:)={sc{k,1},H,trial,step,phase,s/b.R,ep/b.R,b.v(phase+1),ratio,err,gg,rt};
   end
  end
 end
 rows(end+1,:)={sc{k,1},H,b.valid,b.N,b.N*H,old.R*norm(Ci(7:9,:),2),b.R*norm(Ci(7:9,:),2),b.R/old.R,b.domain,b.oneStepBound,b.endGain,b.physical,steps,maxratio,maxms,compileMs};
end
r=struct('passed',~bad,'scope','REV036 nonpredictive finite-step Minkowski-sum invariant union, full physical chart, exact ZOH model, state-proportional extra input box. Same feedback at every tick, no planned input sequence. Uniform per-hold constraints, phase reach-set inclusion and return to entry ball. ODE audits only; no directed rounding/WCET.','cases',cell2table(rows,'VariableNames',{'Case','Dt','Accepted','ReturnSteps','ReturnTime','OldPositionOuterRadius','NewEntryPositionOuterRadius','EntryRadiusRatio','HoldDomain','OneStepBound','ReturnBound','PhysicalReserve','AuditSteps','MaxPhaseRatio','MaxOnlineMs','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Case','Dt','Trial','Step','Phase','StartRatio','EndRatio','EndPhaseBound','EndPhaseRatio','SignedMapExcess','ODEMin','OnlineMs'}),'certificates',{certs});
end

function bound=point_bound36(a,j,d,du,s,fb,S,SA,loc)
% Exact signed nominal endpoint plus componentwise interval error, including
% the nominal Taylor endpoint defect. For all |e|<=q, (p+e)'S(p+e)
% <=p'Sp+2|Sp|'q+q'|S|q. Both bounds are valid; use the tighter one.
v=[d;du];p=a.F(:,:,j)*v;q=a.E(:,:,j)*abs(v)+loc;direct=sqrt(max(0,p'*S*p+2*abs(S*p)'*q+q'*SA*q));
scalar=a.gain(j)*s+a.err(j)+a.beta(j)*norm(du-fb);bound=min(direct,scalar);
end
function [u,al,ok,post]=feedback_select36(a,j,x,nom)
% One deterministic scalar search on the nominal direction within the SAME
% certified node. No solver, no local search exclusion claim. Feasible
% analytic witness from REV035 retained. Each accepted trial explicitly
% certified; no monotonicity of the new bound or global optimality assumed.
[u0,al0,ok0,post0]=feedback_select35(a,j,x,nom);u=u0;al=al0;ok=ok0;post=post0;if ~ok0,return;end
lo=[0;-1;-1;-1];hi=[20;1;1;1];d=x-a.X(:,j);s=norm(a.C(:,:,j)*d);fb=a.K(:,:,j)*d;ub=a.U(:,j)+fb;v=min(hi,max(lo,nom))-ub;act=abs(v)>0;
C1=a.C(:,:,j+1);S=C1'*C1;SA=abs(S);loc=repelem(a.loc(:,j),[4;3;3;3;3;3]);upper=1;
if any(act),upper=min(upper,min((a.cap(act,j)-sign(v(act)).*fb(act))./abs(v(act))));end
upper=max(al0,min(1,max(0,.999*upper)));left=al0;right=upper;
for it=1:13
 if it==1,t=right;else,t=(left+right)/2;end
 ut=ub+t*v;du=ut-a.U(:,j);bound=point_bound36(a,j,d,du,s,fb,S,SA,loc);
 valid=all(abs(du)<=a.cap(:,j))&&all(ut>=lo&ut<=hi)&&bound<=a.r(j+1);
 if valid,left=t;u=ut;al=t;post=a.r(j+1)-bound;if it==1,break;end;else,right=t;end
end
end

function c=feedback_nominal36(x,U,P,H,parts,o)
% Nominal Taylor enclosures do not depend on the perturbation domain.
% Compute each only once for the offline design comparison.
N=size(U,2);c=struct('valid',false,'X',zeros(19,N+1),'trace',{{}},'H',H,'U',U,'P',P,'parts',parts,'o',o);c.X(:,1)=physical_center35(x);
for j=1:N
 tr=taylor_tube19(c.X(:,j),U(:,j),P,H,parts,o,zeros(6,1),true);if ~tr.valid||~tr.passed,return;end
 c.trace{j}=tr;c.X(:,j+1)=physical_center35(tr.endCenter);
end
c.valid=true;
end

function r=signed_filter_test36(P,H)
% Rebuild the same logged proposals. Enlarge terminal entry set using the
% finite-step core; keep same hold maps and same Riccati design for the
% old/new selector comparison, with old scalar witness on every node.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=24;none=struct([]);p0=[0;0;2];c=orbit_funnel32(p0,1,0,P,H,none,o,G);b0=orbit_block33(c,p0,1,0,P,H,none,o,G);tm=tic;b=finite_core36(c,P,H,p0,none,o,.005);coreMs=1000*toc(tm);cc=improved_local_set(P,H,p0);assert(cc.passed);
D=kernel_data32();sc=active_cases26();rows=cell(0,21);audit=cell(0,13);design=cell(0,9);bad=false;funnels={};
for i=[1 2 5 13 22]
 id=D(i,1);x=D(i,4:22)';parts=sc{id,3};duration=1.5;if i==22,duration=3;end;N=max(8,ceil(duration/H));[Z,F]=plan_linear_map18(cc,N);tm=tic;[U,xf,~,nok]=capture_proposal34(x,P,H,N,cc,Z,F);prop=1000*toc(tm);ratio=inf;oldRatio=inf;nt=false;accepted=false;status='CORE_NOT_CERTIFIED';pm=NaN;pos=NaN;vel=NaN;oldpos=NaN;oldal=NaN;newal=NaN;maxms=NaN;steps=0;compileMs=0;termSteps=0;chosenDom=NaN;cacheMs=0;
 if nok,[~,oldRatio]=capture_terminal34(xf,zeros(6,1),c,b0,P,G,parts,o,[]);end
 if b.valid&&nok
  [nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);status='NUMERIC_TERMINAL_NOT_CAPTURED';
  if nt
   tm=tic;cache=feedback_nominal36(x,U,P,H,parts,o);cacheMs=1000*toc(tm);a=struct('valid',false,'phys',NaN);status='NOMINAL_HOLD_REJECT';best=0;
   if cache.valid
    % Offline comparison only. All candidates share the same nominal tube;
    % retain the largest certified ENTRY radius, not the largest domain.
    for dom=[.001 .002 .004 .008]
     tm=tic;[trya,st]=feedback_compile35(x,U,P,H,parts,o,c,b,dom,5*dom,cache);ms=1000*toc(tm);compileMs=compileMs+ms;pp=NaN;rr=NaN;
     if trya.valid
      rr=trya.r(1);Ctry=trya.C(:,:,1)\eye(19);pp=rr*norm(Ctry(8:10,:),2);
      if pp>best,best=pp;a=trya;status=st;chosenDom=dom;end
     elseif ~a.valid,status=st;end
     design(end+1,:)={sc{id,1},i,H,dom,trya.valid,st,pp,trya.phys,ms};
    end
   end
   pm=a.phys;
   if a.valid
    accepted=true;funnels{end+1}=a;Ci=a.C(:,:,1)\eye(19);pos=a.r(1)*norm(Ci(8:10,:),2);vel=a.r(1)*norm(Ci(11:13,:),2);
    % Same maps, metric and gains, original terminal radius only. This
    % separates terminal expansion from changing the online filter.
    [ot,~,~,~,zz]=capture_terminal34(a.X(:,end),zeros(6,1),c,b0,P,G,parts,o,a.pr);
    if ot
     Cend=a.C(:,:,end)\eye(19);rr=.99*min([b0.R-norm(c.C*zz);a.X(1,end)/norm(Cend(1,:));-a.X(16,end)/norm(Cend(16,:))]);
     ix={1:4,5:7,8:10,11:13,14:16,17:19};
     for j=N:-1:1
      Cj=a.C(:,:,j)\eye(19);sg=cellfun(@(ii)norm(Cj(ii,:),2),ix)';ug=vecnorm(a.K(:,:,j)*Cj,2,2);rr=.999*min([a.domain./max(sg,realmin);a.cap(:,j)./max(ug,realmin);(rr-a.err(j))/max(a.gain(j),realmin)]);if rr<=0,break;end
     end
     if rr>0,oldpos=rr*norm(Ci(8:10,:),2);end
    end
    oa=[];na=[];maxms=0;
    for trial=1:3
     xx=physical_center35(x);if trial>1,ix=[8 11];e=zeros(19,1);e(ix(trial-1))=1;xx=xx+.8*a.r(1)*e/norm(a.C(:,:,1)*e);end
     for j=1:N+b.N
      if j<=N
       nom=a.U(:,j)+[.1;.03;-.02;.01];[~,al0,ok0]=feedback_select35(a,j,xx,nom);tm=tic;[u,al,ok,post]=feedback_select36(a,j,xx,nom);rt=1000*toc(tm);oa(end+1)=al0;na(end+1)=al;bad=bad||~ok0||al<al0-1e-12;
      else
       tm=tic;[u,s,ok]=finite_core_input36(xx,a.pr,c,b,c.u0+[.1;.03;-.02;.01]);rt=1000*toc(tm);al0=NaN;al=NaN;post=b.R*b.v(j-N)-s;ok=ok&&post>=-1e-9;
      end
      maxms=max(maxms,rt);if ~ok,bad=true;break;end
      [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gg=inf;for k=1:size(Y,1),yy=Y(k,:)';gg=min(gg,min(gaps(yy,zeros(6,1),u,P,G,makeplanes(yy,P,G,parts,o),o)));end
      xx=Y(end,:)';if j<=N,ep=norm(a.C(:,:,j+1)*(xx-a.X(:,j+1)))/a.r(j+1);else,[zz,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);ep=norm(c.C*zz)/(b.R*b.v(j-N+1));bad=bad||~ck;termSteps=termSteps+1;end
      bad=bad||ep>1+1e-6||gg<-1e-7;steps=steps+1;audit(end+1,:)={sc{id,1},i,H,trial,j,al0,al,post,ep,gg,rt,norm(u),j>N};
     end
    end
    if ~isempty(oa),oldal=median(oa);newal=median(na);end
   end
  end
 end
 rows(end+1,:)={sc{id,1},i,H,N,b.valid,oldRatio,ratio,accepted,status,oldpos,pos,vel,oldal,newal,pm,steps,termSteps,maxms,compileMs+prop+cacheMs,chosenDom,cacheMs};
end
r=struct('passed',~bad,'scope','REV036 same signed flow enclosures, larger finite-step terminal core, state-specific squared ellipsoid bound plus retained scalar witness. Fixed 13 line evaluations at most; no global minimum-change claim. State feedback and actual ZOH, all constraints, static geometry, exact model real arithmetic. Offline synthesis not online, no WCET or general 3-D kernel.','cases',cell2table(rows,'VariableNames',{'Case','Snapshot','Dt','CaptureSteps','CoreAccepted','OldNumericTerminalRatio','NewNumericTerminalRatio','Accepted','Status','OldEntryPositionOuterRadius','NewEntryPositionOuterRadius','NewEntryVelocityOuterRadius','OldMedianFraction','NewMedianFraction','PhysicalReserve','AuditSteps','TerminalAuditSteps','MaxOnlineMs','ProposalCompileMs','SelectedHoldDomain','NominalCacheMs'}),'planCases',cell2table(design,'VariableNames',{'Case','Snapshot','Dt','HoldDomain','Accepted','Status','EntryPositionOuterRadius','PhysicalReserve','OfflineMapMs'}),'audit',cell2table(audit,'VariableNames',{'Case','Snapshot','Dt','Trial','Step','OldFraction','NewFraction','CertificateReserve','EndpointRatio','ODEMin','OnlineMs','InputNorm','TerminalPhase'}),'funnels',{funnels},'core',b,'coreCompileMs',coreMs);
end

function r=shape_review38(P)
% Analytic support identities, geometry only. Common safety radii include margin.
G=CBF_COMMON_GEOMETRY(P);L=P.cableL;s=.10;R=G.loadSafetyRadius;
% t=n'*q; support measured relative to load. No norm approximations.
t=linspace(-1,1,401)';full=max(0,-L*t)+G.cableSafetyRadius;
endpoints=max(-L*t+G.droneSafetyRadius,G.loadSafetyRadius);
core=-G.cableCenterFromLoad*L*t+sqrt(G.cableAxisShort^2+(G.cableAxisLong^2-G.cableAxisShort^2)*t.^2);
coreCaps=max(-G.cableTrimLoad*t,-(L-G.cableTrimDrone)*t)+G.cableSafetyRadius;
legacy=-L/2*t+sqrt(.20^2+((L/2+.02)^2-.20^2)*t.^2);
shift=-s*t+sqrt(R*(R+s)+s*(R+s)*t.^2);
% shift support minus sphere >=0 by support-square identity.
identity=(R*(R+s)+s*(R+s)*t.^2)-(R+s*t).^2-R*s*(1-t).^2;
% Ground safe geometry versus legacy shape; not physical collision verdict.
rows=table(t,full,endpoints,core,coreCaps,legacy,shift,endpoints-full,core-coreCaps,legacy-full,shift-R,identity,'VariableNames',{'NormalDotCable','CapsuleSupport','EndpointHullSupport','CoreEllipseSupport','CoreCapsuleSupport','ID3CenterOnlySupport','ShiftedLoadSupport','EndpointHullReserve','CoreEnclosureReserve','ID3FullCableReserve','ShiftedLoadReserve','ShiftIdentityResidual'});
r=struct('passed',min(endpoints-full)>=-1e-12&&min(core-coreCaps)>=-1e-12&&min(shift-R)>=-1e-12&&max(abs(identity))<1e-12&&min(legacy-full)<0,'scope','Support identities on unit cable. Endpoint hull contains capsule only when using one common separating plane; separate endpoint planes do not prove cable separation. ID3 center-only shape is not full capsule or full vehicle. Common trimmed ellipse is enclosure only with endpoint spheres.','cases',rows,'G',G);
end

function [hs,names,ord,lam]=review_jet38(x,rad,Tr,dr,w,P,G,pl,o,shape,energy,ct)
% Exact interval Taylor coefficients on a component box containing unit states.
% w=[ddT;tx;ty;tz]. CT uses dynamic thrust, raw DT sets ddT=dT=0.
X=i18jet(x,rad,Tr,dr,w(1:3),P,w(4));q=X(14:16);b=i18axis(X(1:4),5);qd=i18cross(X(17:19),q,5);
hs={};names={};ord=[];lam={};
for j=1:numel(pl)
 p=pl(j);n=p.n;off=-n'*p.c-p.support;ss=0;rl=0;rs=0;
 if strcmp(shape,'COM')
  ss=P.m*P.cableL/(P.m+P.mL);dd=directional_offset(n,P,G,o.cableDeg);off=off+dd(p.body);
 elseif p.body==1,ss=P.cableL;rs=G.droneSafetyRadius;rl=rs;
 elseif p.body==2
  if strcmp(shape,'CAPSULE'),ss=[0 P.cableL];rs=G.cableSafetyRadius;rl=rs;
  else,ss=G.cableCenterFromLoad*P.cableL;rs=G.cableAxisShort;rl=G.cableAxisLong;end
 else
  rs=G.loadSafetyRadius;rl=rs;
  if strcmp(shape,'SHIFT_CORE'),ss=.10;rl=rs+ss;rs=sqrt(rs*rl);end
 end
 for s=ss
  z=i18proj(X(8:10),n,5)+i18scale(i18proj(q,n,5),-s)+i18const(off,5);
  if rl==rs,z=z+i18const(-rs,5);else
   nq=i18proj(q,n,5);a=i18const(rs^2,5)+(rl^2-rs^2)*i18conv(nq,nq,5);a(1,1)=max(rs^2,a(1,1));z=z+i18scale(i18sqrt(a),-1);
  end
  hs{end+1,1}=z;names{end+1,1}=sprintf('%s_S%.4g',p.name,s);ord(end+1,1)=2+2*ct;lam{end+1,1}=[2 4 8 16]; %#ok<AGROW>
 end
end
B=b{3}+i18const(-cosd(o.bodyDeg),5);E=i18scale(q{3},-1)+i18const(-cosd(o.cableDeg),5);
if energy
 B=B+i18scale(i18dot(X(5:6),X(5:6),5),-o.bodyRatePenalty);cl=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);E=E+i18scale(i18dot(qd,qd,5),-cl);
 ob=1;oc=1+2*ct;lb=4;lc=[8 8 8];
else,ob=2;oc=2+2*ct;lb=[4 4];lc=[1 2 8 16];end
hs=[hs;{B;E}];names=[names;{'BODY_ANGLE';'CABLE_ANGLE'}];ord=[ord;ob;oc];lam=[lam;{lb;lc}];
if o.tensionEnabled
 Tc=[Tr;dr;repmat(.5*w(1),1,2);zeros(2,2)];t=i18scale(P.m*P.cableL*i18dot(qd,qd,5)+i18scale(i18conv(Tc,i18dot(q,b,5),5),-1),P.mL/(P.m+P.mL))+i18const(-o.tensionMin,5);
 hs{end+1,1}=t;names{end+1,1}='TENSION';ord(end+1,1)=2*ct;lam{end+1,1}=[2 4];
end
end

function [v,l,base,names]=ct_pack38(x,rad,Tr,dr,w,P,G,pl,o,shape,energy,dynamic)
if nargin<12,dynamic=true;end
[h,names,ord,lam]=review_jet38(x,rad,Tr,dr,w,P,G,pl,o,shape,energy,dynamic);v=zeros(numel(h),1);l=[];base=v;
for j=1:numel(h),z=i18stages(h{j},lam{j}(1:ord(j)));v(j)=z(end,1);l=[l;z(1:end-1,1)];base(j)=z(1,1);end %#ok<AGROW>
end

function [g,names]=physical38(x,rad,u,P,G,pl,o)
% Real capsule/endpoint spheres, pure angles, optional tension. No energy
% penalty is silently treated as a physical angle violation.
[g,names]=gaps(x,rad,u,P,G,pl,o);[~,a]=CBF_COMMON_MODEL(x,u,P);n=numel(pl);g(n+1)=a.b3(3)-2*rad(1)-cosd(o.bodyDeg);g(n+2)=-x(16)-rad(5)-cosd(o.cableDeg);
if ~o.tensionEnabled,g(end)=[];names(end)=[];end
names(n+(1:2))={'BODY_ANGLE';'CABLE_ANGLE'};
end

function b=cert_hold38(x,T,Td,w,P,H,G,pl,o,shape,energy,ct,dynamic)
if nargin<13,dynamic=ct;end
% One-hold certificate only, real arithmetic. Original nonlinear unit-state
% flow, fixed normals, full four input components, no recursive claim.
z=x;rad=zeros(6,1);h=H/o.substeps;mn=inf;ph=inf;last=inf;valid=false;physicalGroups=inf(1,5);
for k=1:o.substeps
 s=(k-1)*h;[Tr,dr]=thrust_ranges24(T+Td*s+.5*w(1)*s^2,Td+w(1)*s,w(1),h);
 u=[T+Td*s+.5*w(1)*s^2;w(2:4)];if Tr(1)<0||Tr(2)>20||any(abs(u(2:4))>1),break;end
 df=max(abs(Tr-u(1)))*[0;0;0;1/(P.m+P.mL);0;1/(P.m*P.cableL)];f=CBF_COMMON_MODEL(z,u,P);v=blocknorm(f);r=rad+h*(v+df)+1e-12;
 for it=1:20
  D=variation(z,u,P,r);need=rad+h*(v+df+D)+1e-12;if all(r>=need),break;end;r=max(r,need)*1.05+1e-12;if any(~isfinite(r))||max(r)>1e4,break;end
 end
 if any(~isfinite(r))||max(r)>1e4||any(r<rad+h*(v+df+variation(z,u,P,r))+1e-12),break;end
 if ct
  [F,l]=ct_pack38(z,r,Tr,dr,w,P,G,pl,o,shape,energy,dynamic);mn=min(mn,min(l));last=min(last,min(F));
 else
  % Raw held input: check selected physical/auxiliary barriers over entire box.
  hs=review_jet38(z,r,Tr,dr,w,P,G,pl,o,shape,energy,false);for j=1:numel(hs),mn=min(mn,hs{j}(1,1));end
 end
 g=physical38(z,r,u,P,G,pl,o);ga=gaps(z,r,u,P,G,pl,o);tenN=ga(end)+o.tensionMin-P.mL/(P.m+P.mL)*max(abs(Tr-u(1)));if o.tensionEnabled,g(end)=tenN-o.tensionMin;end;ph=min(ph,min(g));
 ng=numel(pl);gr=startsWith({pl.name},'GROUND');obsMin=inf;if any(~gr),obsMin=min(g(find(~gr)));end;physicalGroups=min(physicalGroups,[obsMin,min(g(find(gr))),g(ng+1),g(ng+2),tenN]);
 rad=rad+h*(variation(z,u,P,r)+df);zn=z+h*f;if min(norm(zn(1:4)),norm(zn(14:16)))<1e-12,break;end
 zz=zn;zn(1:4)=zn(1:4)/norm(zn(1:4));zn(14:16)=zn(14:16)/norm(zn(14:16));rad=rad+blocknorm(zn-zz);z=zn;valid=k==o.substeps;
end
b=struct('valid',valid,'lower',mn,'last',last,'physical',ph,'endCenter',z,'endRadius',rad,'physicalGroups',physicalGroups,'passed',valid&&min([mn;last;ph])>=0);
end

function [A,b,ini,err,names]=ct_rows38(x,T,Td,P,G,pl,o,shape,energy,lo,hi)
z=zeros(6,1);[b,ini,~,names]=ct_pack38(x,z,[T T],[Td Td],zeros(4,1),P,G,pl,o,shape,energy);A=zeros(numel(b),4);S=max(1,max(abs(lo),abs(hi)));
for j=1:4,w=zeros(4,1);w(j)=S(j);v=ct_pack38(x,z,[T T],[Td Td],w,P,G,pl,o,shape,energy);A(:,j)=(v-b)/S(j);end
w=lo+.371*(hi-lo);[v,l]=ct_pack38(x,z,[T T],[Td Td],w,P,G,pl,o,shape,energy);err=max([abs(v-A*w-b)./(1+abs(v));abs(l-ini)./(1+abs(l))]);
end

function [A,b,ini,err,names]=ct_raw_rows38(x,P,G,pl,o,shape,energy)
z=zeros(6,1);[b,ini,~,names]=ct_pack38(x,z,[0 0],[0 0],zeros(4,1),P,G,pl,o,shape,energy,false);A=zeros(numel(b),4);S=[20;1;1;1];
for j=1:4,u=zeros(4,1);u(j)=S(j);v=ct_pack38(x,z,[u(1) u(1)],[0 0],[0;u(2:4)],P,G,pl,o,shape,energy,false);A(:,j)=(v-b)/S(j);end
u=[7.42;-.21;.37;-.12];[v,l]=ct_pack38(x,z,[u(1) u(1)],[0 0],[0;u(2:4)],P,G,pl,o,shape,energy,false);err=max([abs(v-A*u-b)./(1+abs(v));abs(l-ini)./(1+abs(l))]);
end

function [A,b,AR,bR,ini,err,rowNames]=dt_rows38(x,P,H,G,pl,o,shape,energy,rad)
% Exact point h, hdot and hddot where needed; hdot (energy) and hddot
% (configuration) affine in real input. Entire input box vertex error
% bound, not a restricted input search. Raw tension is algebraic.
lo=[0;-1;-1;-1];hi=[20;1;1;1];U=zeros(4,16);V=[];D=[];ini=[];err=0;
for k=1:16
 bits=zeros(4,1);for j=1:4,bits(j)=double(bitget(uint16(k-1),j));end;u=lo+(hi-lo).*bits;U(:,k)=u;
 [hs,names,ord]=review_jet38(x,zeros(6,1),[u(1) u(1)],[0 0],[0;u(2:4)],P,G,pl,o,shape,energy,false);
 if ~isempty(rad),hb=review_jet38(x,rad,[u(1) u(1)],[0 0],[0;u(2:4)],P,G,pl,o,shape,energy,false);else,hb=hs;end
 if k==1,ini=cellfun(@(v)v(1,1),hs(ord>0));rowNames={};for j=1:numel(hs),if ord(j)==2,rowNames=[rowNames;{[names{j} '_B1'];[names{j} '_B2']}];else,rowNames=[rowNames;names(j)];end,end,end
 a=[];d=[];
 for j=1:numel(hs)
  z=hs{j}(:,1);q=hb{j}(:,1);
  if ord(j)==0,a=[a;z(1)];d=[d;max(0,z(1)-q(1))];
  elseif ord(j)==1,a=[a;z(1)+H*z(2)];d=[d;H*max(0,z(2)-q(2))];
  else,a=[a;z(1)+.5*H*z(2);z(1)+H*z(2)+H^2*z(3)];d=[d;0;H^2*max(0,z(3)-q(3))];end %#ok<AGROW>
 end
 V(:,k)=a;D(:,k)=d; %#ok<AGROW>
end
b=V(:,1);A=zeros(numel(b),4);for j=1:4,A(:,j)=(V(:,1+2^(j-1))-b)/(hi(j)-lo(j));end;b=b-A*lo;
err=max(max(abs(V-(A*U+b))./(1+abs(V))));AR=A;bR=b-max(D,[],2);
end

function [u,flag,ms]=review_qp38(A,b,lo,hi,nom,S,qopt)
t=tic;nom=min(hi,max(lo,nom));u=[];flag=1;sc=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));if all(A*nom+b>=0),u=nom;else
 [z,~,flag]=quadprog(2*eye(4),-2*nom./S,-(A.*S')./sc,b./sc,[],[],lo./S,hi./S,[],qopt);
 if flag>0&&~isempty(z)&&all(isfinite(z)),v=min(hi,max(lo,S.*z));if min((A*v+b)./sc)>=-1e-10,u=v;end,end
end;ms=1000*toc(t);
end

function [mu,ub,gap,beta]=review_dual38(A,b,lo,hi,lpopt)
% max-min primal and explicit box-support dual. A negative dual witness
% excludes this entire row system, not all physically safe controls.
c=(hi+lo)/2;d=(hi-lo)/2;sc=max(1e-8,abs(b)+abs(A)*max(abs(lo),abs(hi)));Z=(A.*d')./sc;g=(b+A*c)./sc;m=numel(b);mu=NaN;ub=NaN;gap=NaN;beta=nan(m,1);
[y,~,f]=linprog([zeros(4,1);-1],[-Z ones(m,1)],g,[],[],[-ones(4,1);-inf],[ones(4,1);inf],lpopt);
if f>0&&~isempty(y),mu=min(Z*y(1:4)+g);end
[y,~,f]=linprog([g;ones(4,1)],[Z' -eye(4);-Z' -eye(4)],zeros(8,1),[ones(1,m) zeros(1,4)],1,zeros(m+4,1),[],lpopt);
if f>0&&~isempty(y),beta=max(0,y(1:m));if sum(beta)>0,beta=beta/sum(beta);ub=g'*beta+sum(abs(Z'*beta));gap=ub-mu;end,end
end

function r=joint_redesign38(P,H)
% Matched physical requirements. Shape, angle definition, and tension
% switch are independent. CT dynamic thrust and raw DT are not the same hold.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.substeps=12;o.planeMode='CLOSEST';o.geometryMode=1;o.margin=0;sc=common_cases16(P);mg=(P.m+P.mL)*P.gravity;
x=hover(P);x(14:16)=[sind(30);0;-cosd(30)];x(17:19)=[0;-.8;0];sc(end+1,:)={'nonzero_swing',x,[mg;0;0;0],obs([4;0;3],.4)};
for a=[0 45 90],x=hover(P);x(11)=.65;sc(end+1,:)={sprintf('ell_yaw%d',a),x,[mg;0;0;0],ell25([1.3;.7;2],[.25;.55;.38],[a;25])};end
kernel_path24();lpopt=optimoptions('linprog','Display','none');qopt=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,30);audit=cell(0,10);bad=false;
for k=1:size(sc,1)
 x=sc{k,2};un=sc{k,3};parts=sc{k,4};pl=makeplanes(x,P,G,parts,o);[rad,~,rok]=uniform_second29(x,P,H);if ~rok,rad=[];end
 T=mg;Td=0;if k==7,Td=.2;end;K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);assert(K.ok);clo=[K.nu(1);-1;-1;-1];chi=[K.nu(2);1;1;1];cnom=[2*(min(20,max(0,un(1)))-T-H*Td)/H^2;un(2:4)];
 for sh={'CAPSULE','CORE','SHIFT_CORE','COM'}
  for energy=[false true]
   for tension=[false true]
    o.tensionEnabled=tension;
    for variant=1:3
     ct=variant~=3;dynamic=variant==1;t=tic;robust=NaN;dualR=NaN;robustOK=false;
     if dynamic
      [A,b,ini,err,names]=ct_rows38(x,T,Td,P,G,pl,o,sh{1},energy,clo,chi);lo=clo;hi=chi;nom=cnom;S=[100;.42725;.57001;1];AR=A;bR=b;
     elseif ct
      [A,b,ini,err,names]=ct_raw_rows38(x,P,G,pl,o,sh{1},energy);lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=un;S=[20;1;1;1];AR=A;bR=b;
     else
      [A,b,AR,bR,ini,err,names]=dt_rows38(x,P,H,G,pl,o,sh{1},energy,rad);lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=un;S=[20;1;1;1];
     end
     rowMs=1000*toc(t);[mu,ub,dg,beta]=review_dual38(A,b,lo,hi,lpopt);bad=bad||err>1e-7||(isfinite(dg)&&abs(dg)>1e-5);
     betaR=nan(size(beta));if ~ct&&rok,[robust,dualR,dgr,betaR]=review_dual38(AR,bR,lo,hi,lpopt);bad=bad||(isfinite(dgr)&&abs(dgr)>1e-5);end
     % Point proposal is diagnostic, not guaranteed. DT robust rows separately
     % give a one-hold certificate when feasible (no extra online LP).
     [u,flag,qpms]=review_qp38(A,b,lo,hi,nom,S,qopt);candidate=~isempty(u);qmsR=NaN;
     if ~ct&&rok,[ur,~,qmsR]=review_qp38(AR,bR,lo,hi,nom,S,qopt);robustOK=~isempty(ur)&&min(ini)>=0&&all(AR*ur+bR>=0);end
     cert=false;physical=NaN;lower=NaN;last=NaN;certms=NaN;correction=NaN;endex=NaN;pg=nan(1,5);
     if candidate
      t=tic;if dynamic,w=u;TT=T;dd=Td;else,w=[0;u(2:4)];TT=u(1);dd=0;end
      v=cert_hold38(x,TT,dd,w,P,H,G,pl,o,sh{1},energy,ct,dynamic);certms=1000*toc(t);
      if v.valid,physical=v.physical;lower=v.lower;last=v.last;cert=v.passed&&min(ini)>=0;pg=v.physicalGroups;end
      if dynamic,cert=cert&&CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1));end
      correction=norm((u-min(hi,max(lo,nom)))./S);
      if v.valid,[~,Y]=ode45(@(s,y)CBF_COMMON_MODEL(y,[TT+dd*s+.5*w(1)*s^2;w(2:4)],P),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));endex=max(blocknorm(Y(end,:)'-v.endCenter)-v.endRadius);bad=bad||endex>1e-8;end
     end
     method='DT_RAW';if dynamic,method='CT_D2T';elseif ct,method='CT_RAW';end
     for j=1:numel(b),pv=NaN;if candidate,pv=A(j,:)*u+b(j);end;audit(end+1,:)={sc{k,1},method,sh{1},energy,tension,names{j},beta(j),betaR(j),pv,b(j)+A(j,:)*min(hi,max(lo,nom))};end %#ok<AGROW>
     rows(end+1,:)={sc{k,1},method,sh{1},energy,tension,H,min(ini),mu,ub,dg,robust,dualR,robustOK,candidate,flag,cert,physical,lower,last,correction,rowMs,qpms,qmsR,certms,pg(1),pg(2),pg(3),pg(4),pg(5),endex}; %#ok<AGROW>
    end
   end
  end
 end
end
r=struct('passed',~bad,'scope','Matched full constraint review, CT raw and four-input quadratic thrust point HOCBF plus one-hold interval check; raw DT direct Bernstein QP, uniform full-box remainder versus point proposal. Optional tension; pure angle vs energy internal set. Dual witnesses exclude row feasibility only. No general recursive or WCET proof. DT row time includes offline vertex enclosure but excludes shared radius computation.','cases',cell2table(rows,'VariableNames',{'Case','Method','Shape','Energy','TensionEnabled','H','InitialMin','PointMargin','PointDualUpper','DualGap','UniformMargin','UniformDualUpper','UniformCandidateCertified','PointCandidate','QPFlag','HoldCertified','PhysicalLower','InternalLower','FinalStageLower','ScaledCorrection','RowMs','QPms','UniformQPms','CertMs','ObstacleLower','GroundLower','BodyPureAngleLower','CablePureAngleLower','TensionLowerN','ODEEndExcess'}),'audit',cell2table(audit,'VariableNames',{'Case','Method','Shape','Energy','TensionEnabled','Constraint','PointDualWeight','UniformDualWeight','CandidateResidual','NominalResidual'}));
end

function r=swing_invariant38(P,H)
% Exact invariant family of ORIGINAL 19-state model, not a linearization.
% Body upright, body roll/pitch rates zero, T=Mg, torque xy=0. Arbitrary yaw
% torque within bounds does not change b3. Cable energy conserved, COM
% drifts at constant velocity. Static planes require n'*vG>=0.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.tensionEnabled=true;M=P.m+P.mL;ell=P.m*P.cableL/M;mg=M*P.gravity;cl=ell/(2*P.gravity);rows=cell(0,17);bad=false;
for k=1:8
 th=[10 25 35 45 20 25 30 30];th=th(k);az=37*k; q=[sind(th)*cosd(az);sind(th)*sind(az);-cosd(th)];t=[cosd(th)*cosd(az);cosd(th)*sind(az);sind(th)];wq=.6*t+.25*cross(q,t);wc=cross(q,wq);
 pG=[0;0;2.7];vG=[.65;0;0];parts=obs([0;3.2;2.7],.4);
 if k==2,parts=ell25([0;3.2;2.7],[.3;.65;.4],[45;25]);elseif k==3,parts=[parts,obs([0;-3.2;2.7],.4)];elseif k==4,vG=[0;0;.2];elseif k==5,pG(3)=ell+G.loadSafetyRadius+.02;vG=zeros(3,1);elseif k==6,vG=[0;.65;0];elseif k==7,vG=[0;0;-.2];elseif k==8,vG=[-.5;0;0];end
 x=hover(P);x(8:10)=pG+ell*q;x(11:13)=vG+ell*wq;x(14:16)=q;x(17:19)=wc;E0=-q(3)-cl*dot(wq,wq);angleOK=E0>=cosd(o.cableDeg);coneDeg=acosd(max(-1,min(1,E0)));
 % Build planes using COM envelope, and prefer normal tangent to drift for
 % side obstacles. All chosen normals verified via exact cone support.
 pl=makeplanes(x,P,G,parts,o);geom=inf;drift=inf;
 for j=1:numel(pl)
  p=pl(j);N=p.n;if ~startsWith(p.name,'GROUND')
   n=pG-p.c;if norm(vG)>0,n=n-vG*(vG'*n)/dot(vG,vG);end;if norm(n)>1e-12,N=[N n/norm(n)];end
  end
  best=-inf;nn=p.n;ss=p.support;
  for n=N
   if startsWith(p.name,'GROUND'),rho=0;else,a=parts(sscanf(p.name,'OBS%d_BODY'));rho=norm(plane_axes31(a).*(a.R'*n));end
   d=directional_offset(n,P,G,coneDeg);val=n'*(pG-p.c)-rho+d(p.body);
   if n'*vG>=0&&val>best,best=val;nn=n;ss=rho;end
  end
  pl(j).n=nn;pl(j).support=ss;geom=min(geom,best);drift=min(drift,nn'*vG);
 end
 tension=P.mL*P.gravity*E0;accepted=angleOK&&geom>=0&&drift>=0&&tension>=o.tensionMin&&mg>=0&&mg<=20;
 eerr=0;comerr=0;minp=inf;ang=0;applied=0;ms=NaN;
 if accepted
  for j=1:80
   % A changing held yaw torque still leaves thrust direction exactly upright.
   tm=tic;u=[mg;0;0;.1*sin(j/13)];if j==1,ms=1000*toc(tm);else,ms=max(ms,1000*toc(tm));end
   [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
   for l=1:size(Y,1)
    y=Y(l,:)';[~,a]=CBF_COMMON_MODEL(y,u,P);q=y(14:16);Ev=-q(3)-cl*dot(a.pTdot,a.pTdot);eerr=max(eerr,abs(Ev-E0));comerr=max(comerr,norm(y(8:10)-ell*q-(pG+((j-1)*H+(l-1)*H/4)*vG)));minp=min(minp,min(physical38(y,zeros(6,1),u,P,G,pl,o)));ang=max(ang,acosd(max(-1,min(1,-q(3)))));
   end
   x=Y(end,:)';applied=j;
  end
  bad=bad||eerr>1e-8||comerr>1e-8||minp< -1e-8||ang>coneDeg+1e-7;
 end
 rows(end+1,:)={k,H,th,norm(wq),coneDeg,E0,geom,drift,tension,accepted,applied,eerr,comerr,minp,ang,mg,ms}; %#ok<AGROW>
end
r=struct('passed',~bad&&any(cell2mat(rows(:,10))),'scope','Exact common CT and DT invariant family on upright-body manifold with nonzero spherical cable swing, arbitrary bounded yaw torque, COM ray and exact cone support. No convergence, no future plan, no general recovery from tilted body; tolerance is numerical ODE cross-check only.','cases',cell2table(rows,'VariableNames',{'Case','H','InitialCableDeg','InitialCableSpeed','GuaranteedConeDeg','CableEnergy','GeometryReserve','MinDrift','TensionLower','AnalyticMembership','Applied','EnergyError','COMError','ODEPhysicalMin','ODEMaxCableDeg','Thrust','InputSelectionMaxMs'}));
end

function r=boundary_review38(P)
G=CBF_COMMON_GEOMETRY(P);o=opts();mg=(P.m+P.mL)*P.gravity;rows=cell(0,5);bad=false;
for k=1:4
 x=hover(P);if k==1,x(1:4)=[cosd(20);0;sind(20);0];x(6)=.4;name='BODY_PURE_ANGLE';elseif k==2,x(14:16)=[sind(60);0;-cosd(60)];x(18)=-.4;name='CABLE_PURE_ANGLE';elseif k==3,x(10)=G.loadSafetyRadius;x(13)=-.15;name='LOAD_GROUND';else,x(11)=.65;name='LOAD_OBSTACLE_PLANE';end
 vv=zeros(16,1);hh=NaN;
 for j=1:16
  z=zeros(4,1);for l=1:4,z(l)=double(bitget(uint16(j-1),l));end;u=[20*z(1);2*z(2:4)-1];[f,d]=CBF_COMMON_MODEL(x,u,P);Q=x(1:4);Qd=f(1:4);
  if k==1,hh=d.b3(3)-cosd(o.bodyDeg);vv(j)=2*(Q(1)*Qd(1)-Q(2)*Qd(2)-Q(3)*Qd(3)+Q(4)*Qd(4));elseif k==2,hh=-x(16)-cosd(o.cableDeg);vv(j)=-f(16);elseif k==3,hh=x(10)-G.loadSafetyRadius;vv(j)=f(10);else,c=x(8:10)+[G.loadSafetyRadius+.4;0;0];hh=[-1 0 0]*(x(8:10)-c)-G.loadSafetyRadius-.4;vv(j)=-f(8);end
 end
 bad=bad||abs(hh)>1e-12||max(vv)>=0||max(vv)-min(vv)>1e-12;rows(end+1,:)={name,hh,min(vv),max(vv),max(vv)<0};
end
r=struct('passed',~bad,'scope','Four exact outward physical-boundary derivatives independent of real input; continuous and sampled-data cannot make the full physical safe set invariant. Obstacle uses a tangent plane at a spherical load-obstacle contact, with outward normal -e1. Not an impossibility claim for a smaller internal set.','cases',cell2table(rows,'VariableNames',{'Constraint','BoundaryValue','MinimumDerivative','MaximumDerivative','AllInputOutward'}));
end


function r=solver_audit39(P,H)
% Rebuild the nine REV038 positive-margin/no-candidate cases. LP is diagnostic
% only. Reparameterization covers the entire box; no local input restrictions.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';o.geometryMode=1;o.margin=0;
sc=common_cases16(P);T=(P.m+P.mL)*P.gravity;Td=0;kernel_path24();
lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
qa=optimoptions('quadprog','Algorithm','active-set','Display','none','ConstraintTolerance',1e-10);
rows=cell(0,16);bad=false;
for k=1:9
 if k<=6
  c=3;dynamic=false;energy=false;sh={'CAPSULE','CORE','SHIFT_CORE'};shape=sh{ceil(k/2)};tension=mod(k,2)==0;
 else
  c=4;dynamic=true;energy=true;shape='CORE';if k==9,shape='SHIFT_CORE';end;tension=k==8;
 end
 x=sc{c,2};un=sc{c,3};pl=makeplanes(x,P,G,sc{c,4},o);o.tensionEnabled=tension;
 if dynamic
  K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);lo=[K.nu(1);-1;-1;-1];hi=[K.nu(2);1;1;1];S=[100;.42725;.57001;1];nom=[2*(min(20,max(0,un(1)))-T-H*Td)/H^2;un(2:4)];
  [A,b,ini,err]=ct_rows38(x,T,Td,P,G,pl,o,shape,energy,lo,hi);method='CT_D2T';
 else
  lo=[0;-1;-1;-1];hi=[20;1;1;1];S=[20;1;1;1];nom=un;
  [A,b,ini,err]=ct_raw_rows38(x,P,G,pl,o,shape,energy);method='CT_RAW';
 end
 [old,oldflag,oldms]=review_qp38(A,b,lo,hi,nom,S,qp);
 cc=(lo+hi)/2;dd=(hi-lo)/2;scal=max(1e-8,abs(b)+abs(A)*max(abs(lo),abs(hi)));Z=(A.*dd')./scal;g=(b+A*cc)./scal;
 [y,~,flag]=linprog([zeros(4,1);-1],[-Z ones(size(g))],g,[],[],[-ones(4,1);-inf],[ones(4,1);inf],lp);
 mu=NaN;flag2=NaN;new=[];newms=NaN;lpmin=NaN;newmin=NaN;lpHold=false;newHold=false;
 if flag>0&&~isempty(y)
  z0=min(1,max(-1,y(1:4)));ul=cc+dd.*z0;mu=min(Z*z0+g);lpmin=min((A*ul+b)./scal);
  if mu>0
   % Strict feasible margin; same physical input limits. Original objective
   % in box coordinates, not an axis-priority or a new control cost.
   epsq=min(1e-7,mu/2);D=dd./S;W=D.^2;ws=max(W);
   target=min(hi,max(lo,nom));tm=tic;
   [zz,~,flag2]=quadprog(2*diag(W/ws),2*(D.*((cc-target)./S))/ws,-Z,g-epsq,[],[],-ones(4,1),ones(4,1),z0,qa);
   newms=1000*toc(tm);
   if flag2>0&&~isempty(zz)&&all(isfinite(zz))
    v=cc+dd.*min(1,max(-1,zz));newmin=min((A*v+b)./scal);
    if newmin>=0,new=v;end
   end
   lpHold=solver_hold39(x,ul,T,Td,P,H,G,pl,o,shape,energy,dynamic,ini);
   if ~isempty(new),newHold=solver_hold39(x,new,T,Td,P,H,G,pl,o,shape,energy,dynamic,ini);end
  end
 end
 bad=bad||err>1e-7||(~isempty(new)&&newmin<0)||(isfinite(mu)&&abs(mu-lpmin)>1e-9);
 rows(end+1,:)={sc{c,1},method,shape,energy,tension,min(ini),mu,~isempty(old),oldflag,oldms,flag2,~isempty(new),newms,newmin,lpHold,newHold}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Positive normalized LP witness vs legacy QP and strict-feasible active-set QP on identical full input box. LP and warm start are offline diagnostic only; one-hold certification separate. No claim of general recursive feasibility.','cases',cell2table(rows,'VariableNames',{'Case','Method','Shape','Energy','TensionEnabled','InitialMin','LPMargin','LegacyCandidate','LegacyFlag','LegacyMs','NewFlag','NewCandidate','NewMs','NewResidual','LPWitnessHold','NewHold'}));
end

function ok=solver_hold39(x,u,T,Td,P,H,G,pl,o,shape,energy,dynamic,ini)
if dynamic,w=u;else,T=u(1);Td=0;w=[0;u(2:4)];end
v=cert_hold38(x,T,Td,w,P,H,G,pl,o,shape,energy,true,dynamic);ok=v.passed&&min(ini)>=0;
if dynamic,ok=ok&&CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1));end
end

function d=cone_offset39(n,c,b,angle)
% min c*n'*q over unit q with -b'*q >= cos(angle).
a=c*n;v=norm(a);if v==0,d=0;return;end
t=a'*b;perp=norm(a-t*b);
if t>=v*cosd(angle),d=-v;else,d=-t*cosd(angle)-perp*sind(angle);end
end

function off=all_offset39(n,ctx,P,G)
a=cone_offset39(n,ctx.ell-P.cableL,ctx.b,ctx.cone);
b=cone_offset39(n,ctx.ell,ctx.b,ctx.cone);
off=min([a-G.droneSafetyRadius,min(a,b)-G.cableSafetyRadius,b-G.loadSafetyRadius]);
end

function [x,ctx,pl]=coupled_setup39(k,P,G,H,tension)
% Exact fixed-thrust-axis manifold, including tilted axes; yaw may vary.
% No projected/simplified plant: full 19-state ODE used in test.
tilts=[0 0 20 20 30 35 20 20 41];rels=[20 25 15 20 15 10 45 15 10];
speeds=[-.30 .40 -.35 .35 -.25 .30 -.20 -.20 0];
tilt=tilts(k);rel=rels(k);b=[sind(tilt);0;cosd(tilt)];ex=[cosd(tilt);0;-sind(tilt)];ey=[0;1;0];
az=37*k;d=cosd(az)*ex+sind(az)*ey;d2=-sind(az)*ex+cosd(az)*ey;
q=-cosd(rel)*b+sind(rel)*d;qd=.40*(sind(rel)*b+cosd(rel)*d)+.10*d2;
M=P.m+P.mL;ell=P.m*P.cableL/M;T0=M*P.gravity/b(3);cone=max(1,60-tilt);c0=cosd(cone);
% Positive model-domain thrust floor is optional; with OFF, only nonnegative
% tension is certified, not strict tautness at T=0.
tmin=0;if tension,tmin=.05*M/(P.mL*c0);end
ctx=struct('b',b,'ell',ell,'T0',T0,'cone',cone,'c0',c0,'c',c0+1e-6,'k',sind(cone)*sqrt(2*T0/(P.m*P.cableL)*(1-c0))/P.gravity,'lambda',4,'amin',tmin*b(3)/M-P.gravity,'amax',20*b(3)/M-P.gravity,'a0',P.gravity*(b/b(3)-[0;0;1]),'bbar',b/b(3),'H',H,'n',[],'offset',[],'cplane',[],'rho',[],'tilt',tilt,'tension',tension,'v0',speeds(k),'guard',1e-5);
% Shared supporting plane protects all three parts, exact cone support.
n=[0;0;1];off=all_offset39(n,ctx,P,G);pG=[0;0;max(2.7,-off+.04)];if any(k==[1 3 5 7 8]),pG(3)=-off+.04;end;if any(k==[3 5]),pG(3)=-off+.12;end
w=zeros(3,1);if k==8,w=[0;-.35;0];end
vG=w+ctx.bbar*ctx.v0;
ctx.n=n;ctx.cplane=zeros(3,1);ctx.rho=0;ctx.offset=off-ctx.guard;
if any(k==[2 4 6])
 n=[0;0;-1];margin=.12;if k==2,margin=.05;end;ctx=add_plane39(ctx,P,G,pG,n,margin,[.4;.55;.3],35);
end
if any(k==[1 3 5 7 8 9])
 n=[0;1;0];ctx=add_plane39(ctx,P,G,pG,n,.18,[.35;.55;.4],-35);
end
if any(k==[4 5 6])
 n=[.4;.2;(-1)^(k+1)*.8];n=n/norm(n);ctx=add_plane39(ctx,P,G,pG,n,.12,[.3;.5;.35],48);
end
x=hover(P);x(1:4)=[cosd(tilt/2);0;sind(tilt/2);0];x(8:10)=pG+ell*q;x(11:13)=vG+ell*qd;x(14:16)=q;x(17:19)=cross(q,qd);
pl=struct('n',{},'c',{},'support',{},'body',{},'name',{});
for j=1:size(ctx.n,2)
 for part=1:3
  if j==1,name=sprintf('GROUND%d',part);else,name=sprintf('OBS%d_BODY%d',j-1,part);end
  pl(end+1)=struct('n',ctx.n(:,j),'c',ctx.cplane(:,j),'support',ctx.rho(j),'body',part,'name',name); %#ok<AGROW>
 end
end
end

function ctx=add_plane39(ctx,P,G,pG,n,margin,axes,az)
% Center of a real ellipsoid chosen to give a known shared-cone clearance.
% Rotation only sets support; arbitrary orientation can use same formula.
R=[cosd(az) -sind(az) 0;sind(az) cosd(az) 0;0 0 1];rho=norm(axes.*(R'*n));off=all_offset39(n,ctx,P,G);
ctx.n(:,end+1)=n;ctx.cplane(:,end+1)=pG+(off-rho-margin)*n;ctx.rho(end+1)=rho;ctx.offset(end+1)=off-ctx.guard;
end

function [v,E,d,w,qd,drift,accDrift]=coupled_state39(x,ctx,P)
[~,a]=CBF_COMMON_MODEL(x,[ctx.T0;0;0;0],P);qd=a.pTdot;q=x(14:16);pG=x(8:10)-ctx.ell*q;vG=x(11:13)-ctx.ell*qd;v=vG(3);w=vG-ctx.bbar*v;
E=-ctx.b'*q-P.m*P.cableL/(2*ctx.T0)*dot(qd,qd);
d=sum(ctx.n.*(pG-ctx.cplane),1)'-ctx.rho(:)+ctx.offset(:);drift=ctx.n'*w;accDrift=ctx.n'*ctx.a0;
end

function [D,Dp]=ct_stop39(s,A,lambda)
% Distance under a=-min(A,lambda*s), no finite-time input discontinuity.
s=max(0,s);if s<=A/lambda,D=s/lambda;Dp=1/lambda;else,D=s^2/(2*A)+A/(2*lambda^2);Dp=s/A;end
end

function [A,B,mem,witness]=coupled_rows39(x,ctx,P,dt)
% Rows A*a_z+B>=0. For CT, differential barriers; for DT, exact terminal
% piecewise linear stop and whole-interval Bernstein with energy budget.
[v,E,d,~,qd,drift,accDrift]=coupled_state39(x,ctx,P);c=ctx.n'*ctx.bbar;H=ctx.H;lam=ctx.lambda;
mem=[E-ctx.c-ctx.k*abs(v);d;drift;accDrift;40-ctx.tilt;ctx.amax;-ctx.amin];
if dt,witness=min(ctx.amax,max(ctx.amin,-v/H));else,witness=min(ctx.amax,max(ctx.amin,-lam*v));end
A=[];B=[];
if dt
 for s1=[-1 1]
  for s2=[-1 1]
   A(end+1,1)=-ctx.k*H*(s1+s2);B(end+1,1)=E-ctx.c-ctx.k*s2*v; %#ok<AGROW>
  end
 end
else
 for s=[-1 1]
  A(end+1,1)=ctx.b'*qd/P.gravity+s*ctx.k;B(end+1,1)=lam*(E-ctx.c+s*ctx.k*v); %#ok<AGROW>
 end
end
for j=1:numel(d)
 cj=c(j);s=max(0,-sign(cj)*v);aB=ctx.amax;if cj<0,aB=-ctx.amin;end
 dv=drift(j)+cj*v;
 if cj==0
  if dt,A=[A;0;0];B=[B;d(j)+.5*H*dv;d(j)+H*dv+.5*H^2*accDrift(j)];else,A=[A;0];B=[B;dv+lam*d(j)];end %#ok<AGROW>
  continue
 end
 if aB<=0,mem(end+1,1)=-inf;continue;end
 if dt
  D=stopdist16(s,aB,H);mem(end+1,1)=d(j)-abs(cj)*D;
  aa=.5*H^2*cj;bb=d(j)+H*dv+.5*H^2*accDrift(j);
  A=[A;0;aa];B=[B;d(j)+.5*H*dv;bb]; %#ok<AGROW>
  smax=max([0,-sign(cj)*(v+H*ctx.amin),-sign(cj)*(v+H*ctx.amax)]);
  Nmax=floor(smax/(aB*H))+1;
  for N=0:Nmax
   slope=(N+.5)*H;inter=-.5*aB*H^2*N*(N+1);
   A(end+1,1)=aa+cj*slope*H;B(end+1,1)=bb+cj*slope*v-abs(cj)*inter; %#ok<AGROW>
  end
 else
  [D,Dp]=ct_stop39(s,aB,lam);h=d(j)-abs(cj)*D;mem(end+1,1)=h;
  % At zero velocity require approaching one-sided derivative too.
  aa=0;if s>0||v==0,aa=cj*Dp;end
  A(end+1,1)=aa;B(end+1,1)=dv+lam*h; %#ok<AGROW>
 end
end
end

function [a,info]=coupled_filter39(x,ctx,P,dt,nom)
[A,B,mem,w]=coupled_rows39(x,ctx,P,dt);lo=ctx.amin;hi=ctx.amax;
for j=1:numel(A)
 if A(j)>0,lo=max(lo,-B(j)/A(j));elseif A(j)<0,hi=min(hi,-B(j)/A(j));elseif B(j)<-1e-9,lo=inf;end
end
ok=isfinite(lo)&&isfinite(hi)&&lo<=hi+1e-8;
if ok,if lo>hi,lo=(lo+hi)/2;hi=lo;end;a=min(hi,max(lo,nom));else,a=w;end
info=struct('ok',ok,'minMem',min(mem),'minWitness',min(A*w+B),'minRows',min(A*a+B),'width',hi-lo,'lo',lo,'hi',hi);
end

function u=coupled_input39(a,t,ctx,P)
u=[(P.m+P.mL)*(P.gravity+a)/ctx.b(3);0;0;.1*sin(t*2)];
end

function dx=coupled_rhs39(t,x,ctx,P,nom)
[a,info]=coupled_filter39(x,ctx,P,false,nom);assert(info.ok,'CBF39:CTInterval','CT row interval empty in integrator trial state');u=coupled_input39(a,t,ctx,P);dx=CBF_COMMON_MODEL(x,u,P);
end

function r=coupled_brake39(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;rows=cell(0,22);bad=false;
for k=1:9
 for tension=[false true]
  for dt=[false true]
   [x,ctx,pl]=coupled_setup39(k,P,G,H,tension);o.tensionEnabled=tension;
   [~,inf0]=coupled_filter39(x,ctx,P,dt,0);initial=inf0.minMem;accepted=initial>=-1e-12&&ctx.tilt<=40&&ctx.amax>0&&ctx.amin<0;
   applied=0;minMem=inf;minW=inf;minRows=inf;minPhys=inf;minT=inf;axisErr=0;maxMs=0;maxCorr=0;minWidth=inf;v0=ctx.v0;vEnd=v0;invalid=0;
   if accepted
    for j=1:80
     tk=(j-1)*H;nom=sign(v0)*(.60+.3*cos(2*tk));if v0==0,nom=.2;end
     tm=tic;[a,info]=coupled_filter39(x,ctx,P,dt,nom);u=coupled_input39(a,tk,ctx,P);maxMs=max(maxMs,1000*toc(tm));
     minMem=min(minMem,info.minMem);minW=min(minW,info.minWitness);minRows=min(minRows,info.minRows);minWidth=min(minWidth,info.width);maxCorr=max(maxCorr,abs(a-nom));
     if ~info.ok||info.minMem< -1e-7||info.minRows< -1e-7||info.minWitness< -1e-7,invalid=invalid+1;break;end
     oo=odeset('RelTol',1e-10,'AbsTol',1e-12);
     if dt,[tt,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(tk,tk+H,5),x,oo);
     else,[tt,Y]=ode45(@(t,y)coupled_rhs39(t,y,ctx,P,nom),linspace(tk,tk+H,5),x,oo);end
     for m=1:size(Y,1)
      y=Y(m,:)';uu=u;
      if ~dt,[av,ii]=coupled_filter39(y,ctx,P,false,nom);uu=coupled_input39(av,tt(m),ctx,P);minMem=min(minMem,ii.minMem);minRows=min(minRows,ii.minRows);minW=min(minW,ii.minWitness);end
      [~,aux]=CBF_COMMON_MODEL(y,uu,P);gg=physical38(y,zeros(6,1),uu,P,G,pl,o);minPhys=min(minPhys,min(gg));
      ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*dot(aux.pTdot,aux.pTdot)-uu(1)*dot(y(14:16),aux.b3));minT=min(minT,ten);axisErr=max(axisErr,norm(aux.b3-ctx.b));
     end
     x=Y(end,:)';[vEnd,~]=coupled_state39(x,ctx,P);[~,ii]=coupled_filter39(x,ctx,P,dt,nom);minMem=min(minMem,ii.minMem);applied=j;
    end
    bad=bad||invalid>0||applied~=80||minMem< -1e-7||minPhys< -1e-7||minRows< -1e-7||minW< -1e-7||axisErr>1e-7||minT< -1e-7;
   end
   label='CT_CONTINUOUS';if dt,label='DT_ZOH';end
   rows(end+1,:)={k,label,tension,H,ctx.tilt,ctx.cone,ctx.T0,initial,accepted,applied,v0,vEnd,minMem,minW,minRows,minPhys,minT,axisErr,maxMs,maxCorr,minWidth,invalid}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&any(cell2mat(rows(:,9))),'scope','Exact fixed body thrust-axis manifold (tilted or upright), nonzero cable swing, COM acceleration along axis relative to horizontal baseline. Shared cone support all parts; CT braking differential rows and DT exact ZOH stopping rows share an energy reserve; yaw free. No claim of arbitrary body recovery or general 3D avoidance; CT integrated continuously, not CT point rows held. Tension OFF nonnegative only. Numerical ODE cross-check not proof or WCET.','cases',cell2table(rows,'VariableNames',{'Case','Method','TensionEnabled','H','BodyTiltDeg','RelativeConeDeg','BaselineThrust','InitialMembership','Accepted','Applied','InitialCOMVz','FinalCOMVz','MinMembership','MinWitnessResidual','MinSelectedResidual','MinPhysical','MinTensionN','AxisError','MaxSampleFilterMs','MaxAccelCorrection','MinIntervalWidth','Invalid'}));
end

function [r1,dth]=body_upper39(l,tau,P,H)
% |omega x l| <= gamma ||l||^2 for diagonal positive inertia.
% Norm drift bound r(s)<=r0+s||tau||, gyroscopic perturbation integrated.
% Convex norm chord for l0+s*tau retains the sign of braking.
r=norm(l);a=norm(tau);Jmin=min(P.J);gamma=.5*(1/Jmin-1/max(P.J));v=norm(l+H*tau);
r1=v+gamma*(H*r^2+H^2*r*a+H^3*a^2/3);
dth=(H*(r+v)/2+gamma*(H^2*r^2/2+H^3*r*a/3+H^4*a^2/12))/Jmin;
end

function dx=body_ct39(t,x,P,k)
l=P.J(:).*x(5:7);r=norm(l);tau=-k*l/max(r,1e-15);dx=CBF_COMMON_MODEL(x,[(P.m+P.mL)*P.gravity;tau],P); %#ok<INUSD>
end

function r=body_momentum39(P,H)
% Body-only analytic invariance for the full three-axis angular dynamics.
% CT uses continuous torque damping; DT uses a held, proportional witness.
% Other physical constraints are not inferred from body-only invariance.
Jmin=min(P.J);gamma=.5*(1/Jmin-1/max(P.J));R=.04;k=min(1/H,1/R);alpha=k*H;
rho=1-alpha+gamma*H*R*(1+alpha+alpha^2/3);
Dold=H*(1+alpha/2)/Jmin;
Dnew=(H*(1-alpha/2)+gamma*H^2*R*(.5+alpha/3+alpha^2/12))/Jmin;
ellOld=Dold/(1-rho);ellNew=Dnew/(1-rho);thetaMax=deg2rad(40)-1e-6;
assert(rho<1&&ellNew<=ellOld+1e-12);
rows=cell(0,18);bad=false;oo=odeset('RelTol',1e-11,'AbsTol',1e-13);
for j=1:80
 theta=deg2rad(5+34*mod(j-1,20)/19);az=2*pi*j/80;ax=[cos(az);sin(az);0];
 x=hover(P);x(1:4)=[cos(theta/2);ax*sin(theta/2)];
 v=[sin(1.73*j);cos(.81*j);sin(.37*j)];v=v/norm(v);
 % Boundary-near DT states, or CT-only states beyond the conservative DT set.
 if j<=60,rr=.98*min(R,(thetaMax-theta)/ellNew)*( .35+.65*mod(j,5)/4);
 else,rr=.95*sqrt(2*Jmin*(thetaMax-theta));end
 l=rr*v;x(5:7)=l./P.J(:);hct=thetaMax-theta-rr^2/(2*Jmin);
 hold=thetaMax-theta-ellOld*rr;hnew=thetaMax-theta-ellNew*rr;
 dtOK=rr<=R&&hnew>=0;ctOK=hct>=0;
 ctMin=NaN;dtMin=NaN;dtBound=NaN;endBound=NaN;pathEx=NaN;rEx=NaN;dtCycles=0;ctCycles=0;
 % For CT witness tau=-l/||l||, r decreases at 1 Nm until zero.
 % Stop at t=min(H,.9*r) to avoid the discontinuity at rest in the numerical
 % check. The proof uses zero torque after reaching r=0.
 if ctOK
  h=min(H,.9*rr);[~,Y]=ode45(@(t,y)body_ct39(t,y,P,1),linspace(0,h,9),x,oo);ctMin=inf;
  for i=1:size(Y,1),[~,a]=CBF_COMMON_MODEL(Y(i,:)',zeros(4,1),P);th=acos(max(-1,min(1,a.b3(3))));lr=norm(P.J(:).*Y(i,5:7)');ctMin=min(ctMin,thetaMax-th-lr^2/(2*Jmin));end
  ctCycles=1;bad=bad||ctMin< -1e-8;
 end
 if dtOK
  dtMin=inf;dtBound=inf;endBound=inf;pathEx=-inf;rEx=-inf;y=x;
  for i=1:16
   [~,a]=CBF_COMMON_MODEL(y,zeros(4,1),P);th=acos(max(-1,min(1,a.b3(3))));l=P.J(:).*y(5:7);rr0=norm(l);tau=-k*l;[ru,du]=body_upper39(l,tau,P,H);
   dtBound=min(dtBound,thetaMax-th-du-ellNew*ru);endBound=min(endBound,R-ru);
   [~,Y]=ode45(@(~,yy)CBF_COMMON_MODEL(yy,[(P.m+P.mL)*P.gravity;tau],P),linspace(0,H,9),y,oo);
   maxTh=th;for m=1:size(Y,1),[~,aa]=CBF_COMMON_MODEL(Y(m,:)',zeros(4,1),P);maxTh=max(maxTh,acos(max(-1,min(1,aa.b3(3)))));end
   y=Y(end,:)';[~,aa]=CBF_COMMON_MODEL(y,zeros(4,1),P);th1=acos(max(-1,min(1,aa.b3(3))));r1=norm(P.J(:).*y(5:7));
   pathEx=max(pathEx,maxTh-th-du);rEx=max(rEx,r1-ru);dtMin=min(dtMin,thetaMax-th1-ellNew*r1);dtCycles=i;
   bad=bad||norm(tau)>1+1e-12||min([dtBound,endBound,dtMin])< -1e-8||pathEx>1e-8||rEx>1e-8;
  end
 end
 rows(end+1,:)={j,rad2deg(theta),rr,H,rho,ellOld,ellNew,hct,hold,hnew,ctOK,dtOK,ctCycles,dtCycles,ctMin,dtMin,pathEx,rEx}; %#ok<AGROW>
end
r=struct('passed',~bad&&any(cell2mat(rows(:,12))),'scope','Body-only exact CT angular momentum stopping and DT held torque signed chord bound. Full three-axis body model; no guarantee of simultaneous cable/geometry safety. R=.04 is design radius; torque norm <=1 sufficient for component bounds. Real arithmetic analytical proof; ODE cross-check not global verification.','cases',cell2table(rows,'VariableNames',{'Case','InitialTiltDeg','InitialMomentum','H','DTContraction','OldStopCoefficient','NewStopCoefficient','CTReserve','OldDTReserve','NewDTReserve','CTMember','DTMember','CTChecks','DTCycles','CTMinReserve','DTMinReserve','PathBoundExcess','MomentumBoundExcess'}));
end


function r=late_bound39(P,H)
% REV038 exact late-load snapshot, sphere and full physical radius.
% Bound all admissible measurable inputs, including varying inputs.
% q_xy(0)=0, wc(0)=0; |wc(t)|<=Tmax*t/(m*L).
% Bound horizontal position drift from the inertial nominal line.
G=CBF_COMMON_GEOMETRY(P);x=hover(P);x(11)=1.5;M=P.m+P.mL;L=P.cableL;a=20/(P.m*L);c=[.98;0;2];R=.4+G.loadSafetyRadius;
rows=cell(0,8);bad=false;
for h=unique([.01 .025 .05 H])
 dxy=a/(2*M)*(20*h^4/12+P.m*L*a^2*h^6/30);
 dz=.5*h^2*(P.gravity+(20+P.m*L*a^2*h^2)/M);
 p=x(8:10)+h*x(11:13);nom=norm(p-c)-R;
 upper=hypot(norm(p(1:2)-c(1:2))+dxy,abs(p(3)-c(3))+dz)-R;
 mx=-inf;mn=inf;
 for j=1:16
  bit=zeros(4,1);for i=1:4,bit(i)=double(bitget(uint16(j-1),i));end;u=[20*bit(1);2*bit(2:4)-1];
  [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 h],x,odeset('RelTol',1e-11,'AbsTol',1e-13));v=norm(Y(end,8:10)'-c)-R;mx=max(mx,v);mn=min(mn,v);
 end
 bad=bad||mx>upper+1e-8;rows(end+1,:)={h,nom,dxy,dz,upper,upper<0,mn,mx}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','REV038 late upright sphere approach. Upper bound on actual terminal load-sphere clearance for ALL bounded time-varying inputs. Negative upper bound proves protective-volume violation, not physical material contact. Vertex ODEs are independent cross-check only; nonnegative upper bound proves nothing about feasibility.','cases',cell2table(rows,'VariableNames',{'H','NominalGap','XYDeviationUpper','ZDeviationUpper','AllInputGapUpper','Impossible','VertexMinGap','VertexMaxGap'}));
end


function [A,B,V,ix]=com_linear40(P,d2t)
% Coordinates: quaternion vector, body omega, COM velocity error, cable xy,
% cable angular velocity xy, optionally T-Mg and Tdot. Position is retained
% separately, never dropped from the physical model or the safety tests.
[A0,B0]=hover_linear(P);ii=[1:6 10:16];A=A0(ii,ii);B=B0(ii,:);M=P.m+P.mL;
A(7:9,:)=0;A(7,2)=2*P.gravity;A(8,1)=-2*P.gravity;
B(7:9,:)=0;B(9,1)=1/M;
ix={1:3,4:6,7:9,10:11,12:13};
if d2t
 A=[A B(:,1) zeros(13,1);zeros(2,15)];A(14,15)=1;
 B=[zeros(13,1) B(:,2:4);zeros(2,4)];B(15,1)=1;ix=[ix,{14:15}];
end
V=zeros(3,size(A,1));V(:,7:9)=eye(3);
end

function [z,pG]=com_chart40(x,P,vr,d2t)
q=x(14:16);qd=cross(x(17:19),q);ell=P.m*P.cableL/(P.m+P.mL);
pG=x(8:10)-ell*q;z=[x(2:7);x(11:13)-ell*qd-vr;q(1:2);x(17:18)];
if d2t,z=[z;x(20)-(P.m+P.mL)*P.gravity;x(21)];end
end

function x=com_unchart40(z,pG,P,vr,d2t)
a=z(1:3);qxy=z(10:11);wcxy=z(12:13);assert(norm(a)<1&&norm(qxy)<1);
q=[qxy;-sqrt(1-qxy'*qxy)];wc=[wcxy;-qxy'*wcxy/q(3)];qd=cross(wc,q);ell=P.m*P.cableL/(P.m+P.mL);
x=[sqrt(1-a'*a);a;z(4:6);pG+ell*q;vr+z(7:9)+ell*qd;q;wc];
if d2t,x=[x;(P.m+P.mL)*P.gravity+z(14);z(15)];end
end

function [dx,u]=com_rhs40(x,v,P,d2t)
% v = [T-Mg; tau] for RAW, [Tddot; tau] for D2T.
if d2t,u=[x(20);v(2:4)];else,u=[(P.m+P.mL)*P.gravity+v(1);v(2:4)];end
dx=CBF_COMMON_MODEL(x(1:19),u,P);
if d2t,dx=[dx;x(21);v(1)];end
end

function f=com_zrhs40(x,v,P,d2t)
[dx,u]=com_rhs40(x,v,P,d2t);[~,a]=CBF_COMMON_MODEL(x(1:19),u,P);
f=[dx(2:7);u(1)*a.b3/(P.m+P.mL)-[0;0;P.gravity];dx(14:15);dx(17:18)];
if d2t,f=[f;dx(20:21)];end
end

function co=com_remainder40(P,k,Tfactor,d2t)
% If block norms <= k_i*s and |T-Mg|<=Tfactor*s, chart radii <=.5,
% physical T<=20, the exact nonlinear residual has block norm <= co_i*s^2.
% Quaternion: b3=e3+2*[ay;-ax;0]+r_b, ||r_b||<=3||a||^2.
% Cable: ||q+e3||<=2||qxy||; horizontal wc is a physical chart.
a=k(1);w=k(2);q=k(4);c=k(5);J=P.J(:);M=P.m+P.mL;L=P.cableL;
co=[.75*a*w;(max(J)-min(J))/min(J)*w^2; ...
 (60*a^2+2*Tfactor*a)/M;1.5*q*c; ...
 (20*(3*a^2+4*q*a)+Tfactor*(2*a+q))/(P.m*L)];
if d2t,co=[co;0];end
end

function y=block_linear40(row,ix,co)
% Upper bound on |row*r| given Euclidean block residual bounds.
y=0;for j=1:numel(ix),y=y+norm(row(:,ix{j}),2)*co(j);end
end

function c=com_cert40(P,H,mode)
% Construct a sufficient invariant motion set, with a continuum of
% certified inputs around one stabilizing witness. No trajectory prediction
% or online cell search. All numerical matrix inequalities are real-arithmetic
% checks, not outward-rounded interval arithmetic.
d2t=contains(mode,'D2T');dt=startsWith(mode,'DT');[A,B,V,ix]=com_linear40(P,d2t);n=size(A,1);nb=numel(ix);
mg=(P.m+P.mL)*P.gravity;assert(mg>0&&mg<20&&P.dstx==0&&P.dsty==0);
% Same linear plant and period for feedback design; CT executes continuous
% feedback, DT executes held feedback. The metric is separately constructed.
E=expm([A B;zeros(4,n+4)]*H);Ad=E(1:n,1:n);Bd=E(1:n,n+1:end);
Q=diag([4*ones(1,3),.5*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);
if d2t,Q=blkdiag(Q,diag([.2 .01]));Ru=diag([1e-4 1 1 1]);else,Ru=diag([.2 1 1 1]);end
[K,~]=riccati(Ad,Bd,Q,Ru);Acl=A+B*K;D=Ad+Bd*K;
if dt
 assert(max(abs(eig(D)))<1,'CBF40:DTLinearStable');
 S=reshape((eye(n*n)-kron(D',D'))\Q(:),n,n);
else
 assert(max(real(eig(Acl)))<0,'CBF40:CTLinearStable');
 S=reshape(-(kron(eye(n),Acl')+kron(Acl',eye(n)))\Q(:),n,n);
end
S=(S+S')/2;C=chol(S);Ci=C\eye(n);kg=vecnorm(K*Ci,2,2);
% Augmented linear state [z;pG error] captures signed rest-point motion.
AA=[A zeros(n,3);V zeros(3)];BB=[B;zeros(3,4)];F=[AA BB;zeros(4,n+7)];
Z=expm(abs(AA)*H);Ju=H*Z*abs(BB);Jr=H*Z(:,1:n);
N=16;FF=cell(N+1,1);EE=cell(N+1,1);JB=cell(N+1,1);
for j=0:N
 U=expm(F*(H*j/N));EE{j+1}=U(1:n+3,1:n+3);JB{j+1}=U(1:n+3,n+4:end);
 FF{j+1}=EE{j+1}(:,1:n)+JB{j+1}*K;
end
Dpos=FF{end}(n+1:end,:);der=Z*abs([Acl;V]*Ci);pad=H/(2*N);
% Perturbation radii are chosen from the available contraction margin,
% NOT a local search around the nominal input. All accepted inputs are
% certified. Outside this sufficient family feasibility is undecided.
if dt
 rho=norm(C*D*Ci,2);assert(rho<1,'CBF40:DTMetric');
 unit=sum(vecnorm(C*Bd,2,1)'.*kg);e=kg*min(.25,(1-rho)/(4*max(unit,eps)));
 lin=zeros(nb,1);
 for j=1:nb
  for t=1:N+1,lin(j)=max(lin(j),norm(FF{t}(ix{j},:)*Ci,2));end
  lin(j)=lin(j)+pad*norm(der(ix{j},:),'fro')+norm(Ju(ix{j},:)*e);
 end
 % Bound the remainder convolution with positive matrix majorants. Retain
 % signed multiplication by C at the sampled kernels, pad between samples.
 Gend=zeros(nb,1);Gb=zeros(nb);dE=Z*abs(AA(:,1:n));
 for j=1:nb
  for t=1:N+1,Gend(j)=max(Gend(j),norm(C*EE{t}(1:n,ix{j}),2));end
  Gend(j)=H*(Gend(j)+pad*norm(abs(C)*dE(1:n,ix{j}),'fro'));
  for l=1:nb,Gb(j,l)=norm(Jr(ix{j},ix{l}),2);end
 end
 best=0;
 for fac=[1.02 1.05 1.1 1.2 1.5 2]
  k=fac*max(lin,1e-14);tf=kg(1)+e(1);if d2t,tf=k(end);end
  co=com_remainder40(P,k,tf,d2t);g=Gb*co;ge=Gend'*co;
  cap=min([(k-lin)./(g+1e-100);(1-rho)/(4*max(ge,eps));.5/k(1);.5/k(4)]);
  R=.8*cap;if R>best,best=R;kk=k;cc=co;gg=g;gee=ge;end
 end
 R=best;k=kk;co=cc;gain=gg;ge=gee;tf=kg(1)+e(1);if d2t,tf=k(end);end
 rhoB=rho+sum(vecnorm(C*Bd,2,1)'.*e)+ge*R;
 assert(rhoB<1&&all(lin+gain*R<k));decay=NaN;Lmap=Dpos/(eye(n)-D);
else
 lambda=.5*min(eig(Ci'*Q*Ci));assert(lambda>0);
 unit=sum(vecnorm(C*B,2,1)'.*kg);e=kg*min(.25,lambda/(4*max(unit,eps)));
 k=cellfun(@(j)norm(Ci(j,:),2),ix)';tf=kg(1)+e(1);if d2t,tf=k(end);end
 co=com_remainder40(P,k,tf,d2t);ge=block_linear40(C,ix,co);R=.8*min([lambda/(4*max(ge,eps));.5/k(1);.5/k(4)]);
 decay=lambda/2;rho=NaN;rhoB=NaN;lin=k;gain=zeros(nb,1);Lmap=-V/Acl;
 assert(sum(vecnorm(C*B,2,1)'.*e)+ge*R<=lambda-decay+1e-12);
end
% Enforce all physical input limits and the pure body/cable angles and
% positive tension for the WHOLE certified tube. D2T T comes from the
% state, not a raw input cap. No arbitrary bound on Tddot is imposed here.
R=min([R;.95*min(mg,20-mg)/max(tf,eps);.95./max(kg(2:4)+e(2:4),eps)]);
for j=1:50
 a=k(1)*R;q=k(4)*R;tl=mg-tf*R;tu=mg+tf*R;
 margin=[1-2*a^2-cosd(40);sqrt(1-q^2)-cosd(60);P.mL/(P.m+P.mL)*tl*(1-2*(a+q)^2)-.05;tl;20-tu;1-(kg(2:4)+e(2:4))*R];
 if min(margin)>0&&1-2*(a+q)^2>0,break;end;R=R/2;
end
assert(R>0&&min(margin)>0&&a<=.5&&q<=.5);
if dt,rhoB=rho+sum(vecnorm(C*Bd,2,1)'.*e)+ge*R;assert(rhoB<1&&all(lin+gain*R<k));end
c=struct('mode',mode,'dt',dt,'d2t',d2t,'H',H,'A',A,'B',B,'V',V,'K',K,'C',C,'Ci',Ci,'R',R,'e',e,'kg',kg,'k',k,'co',co,'ix',{ix},'rho',rho,'rhoB',rhoB,'decay',decay,'Lmap',Lmap,'D',D,'Ad',Ad,'Bd',Bd,'FF',{FF},'JB',{JB},'Ju',Ju,'Jr',Jr,'der',der,'pad',pad,'mg',mg,'margin',margin,'tf',tf,'ge',ge,'lin',lin,'gain',gain);
end

function pl=com_planes40(x,P,G,parts,o)
% Real capsule, both endpoint spheres. Fixed separating normals selected
% initially from actual geometry; no renewal is assumed in this proof.
pp=makeplanes(x(1:19),P,G,parts,o);ell=P.m*P.cableL/(P.m+P.mL);
pl=struct('n',{},'c',{},'support',{},'body',{},'name',{},'offset',{},'rad',{});
for j=1:numel(pp)
 p=pp(j);if p.body==1,cs=ell-P.cableL;rs=G.droneSafetyRadius;
 elseif p.body==3,cs=ell;rs=G.loadSafetyRadius;
 else,cs=[ell-P.cableL ell];rs=G.cableSafetyRadius;end
 for k=1:numel(cs),z=p;z.offset=cs(k);z.rad=rs;pl(end+1)=z;end %#ok<AGROW>
end
end

function g=com_plane_coeff40(c,pl)
% Directional reserve in rest-point coordinates. Each row protects a sphere
% or one endpoint of a capsule along one fixed separating plane.
n=size(c.A,1);Qmap=zeros(3,n);Qmap(1:2,10:11)=eye(2);g=pl;
for j=1:numel(pl)
 p=pl(j);v=p.n(:)';f=p.offset;W=[v*c.Lmap v];row=[f*v*Qmap v];
 if c.dt
  aa=0;
  for t=1:numel(c.FF),aa=max(aa,norm((row*c.FF{t}-v*c.Lmap)*c.Ci));end
  aa=aa+c.pad*norm(abs(row)*c.der)+abs(row)*c.Ju*c.e;
  bb=block_linear40(abs(row)*c.Jr,c.ix,c.co)+abs(f*v(3))*c.k(4)^2;
  drift1=abs(W*c.JB{end})*c.e;
  drift2=block_linear40(abs(W)*c.Jr,c.ix,c.co);
  aa=max(aa,drift1/(1-c.rhoB));bb=max(bb,drift2/(1-c.rhoB^2));
 else
  aa=norm((f*v*Qmap-v*c.Lmap)*c.Ci);bb=abs(f*v(3))*c.k(4)^2;
  drift1=abs(v*c.Lmap*c.B)*c.e;drift2=block_linear40(v*c.Lmap,c.ix,c.co);
  aa=max(aa,drift1/c.decay);bb=max(bb,drift2/(2*c.decay));
 end
 g(j).a=aa;g(j).b=bb;g(j).drift1=drift1;g(j).drift2=drift2;
end
end

function [mem,s,h,pstar]=com_member40(x,c,g,P,vr)
[z,pG]=com_chart40(x,P,vr,c.d2t);s=norm(c.C*z);pstar=pG+c.Lmap*z;h=zeros(numel(g),1);dr=h;
for j=1:numel(g),p=g(j);h(j)=p.n'*(pstar-p.c)-p.support-p.rad-p.offset*p.n(3)-p.a*s-p.b*s^2;dr(j)=p.n'*vr;end
% Norm of unit constraints checked separately; strict tension and physical
% inputs follow from the certificate, not from this membership number.
mem=[c.R-s;h;dr];
if x(1)<=0||x(16)>=0||abs(norm(x(1:4))-1)>1e-7||abs(norm(x(14:16))-1)>1e-7||abs(x(14:16)'*x(17:19))>1e-7,mem=[-inf;mem];end
end

function [v,delta]=com_select40(z,c,nom)
% Exact diagonal-cost projection onto the PROVED sufficient input box.
% This is not a claim of global optimum over the true safe input set.
s=norm(c.C*z);w=c.K*z;lo=w-c.e*s;hi=w+c.e*s;
v=min(hi,max(lo,nom));delta=v-w;
end

function dx=com_closed40(~,x,c,P,vr,nom)
z=com_chart40(x,P,vr,c.d2t);v=com_select40(z,c,nom);dx=com_rhs40(x,v,P,c.d2t);
end

function r=com_energy40(P,H)
% Exact nonlinear COM/cable energy identity and independent finite
% differences of RAW / D2T chart and remainder. Includes nonzero rates.
rows=cell(0,10);bad=false;M=P.m+P.mL;ell=P.m*P.cableL/M;
for d2t=[false true]
 [A,B,~,ix]=com_linear40(P,d2t);n=size(A,1);errLin=0;hh=1e-6;
 for j=1:n,z=zeros(n,1);z(j)=hh;x=com_unchart40(z,[0;0;3],P,zeros(3,1),d2t);y=com_unchart40(-z,[0;0;3],P,zeros(3,1),d2t);errLin=max(errLin,norm((com_zrhs40(x,zeros(4,1),P,d2t)-com_zrhs40(y,zeros(4,1),P,d2t))/(2*hh)-A(:,j),inf));end
 x=com_unchart40(zeros(n,1),[0;0;3],P,zeros(3,1),d2t);
 for j=1:4,v=zeros(4,1);v(j)=hh;errLin=max(errLin,norm((com_zrhs40(x,v,P,d2t)-com_zrhs40(x,-v,P,d2t))/(2*hh)-B(:,j),inf));end
 for j=1:100
  z=.3*randn(n,1);z(1:3)=z(1:3)*min(1,.49/max(norm(z(1:3)),eps));z(10:11)=z(10:11)*min(1,.49/max(norm(z(10:11)),eps));
  v=[3*(2*rand-1);2*rand(3,1)-1];if d2t,z(14)=v(1);v(1)=100*(2*rand-1);end
  vr=randn(3,1);x=com_unchart40(z,[0;0;3],P,vr,d2t);[dx,u]=com_rhs40(x,v,P,d2t);[~,a]=CBF_COMMON_MODEL(x(1:19),u,P);
  q=x(14:16);qd=a.pTdot;qdd=cross(dx(17:19),q)+cross(x(17:19),qd);ag=a.aLoad-ell*qdd;
  ec=-qd(3)-P.m*P.cableL/(M*P.gravity)*(qd'*qdd);ee=ag'*qd/P.gravity;
  f=com_zrhs40(x,v,P,d2t);res=f-A*z-B*v;k=cellfun(@(i)norm(z(i)),ix)';co=com_remainder40(P,k,abs(u(1)-M*P.gravity),d2t);
  ex=max(cellfun(@(i)norm(res(i)),ix)'-co);[zr,~]=com_chart40(x,P,vr,d2t);
  ce=norm(ag-u(1)*a.b3/M+[0;0;P.gravity]);ze=norm(z-zr);bad=bad||max([abs(ec-ee),ce,ze,errLin,ex])>1e-7;
  rows(end+1,:)={d2t,j,H,ec,ee,abs(ec-ee),ce,ze,ex,errLin}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Exact COM acceleration and cable energy derivative identities on original 19-state model; independent chart finite differences and nonlinear remainder probes. Finite probes audit algebra only.','cases',cell2table(rows,'VariableNames',{'D2T','Case','H','EnergyDerivative','COMEnergyDerivative','EnergyIdentityError','COMIdentityError','ChartError','RemainderExcess','LinearizationError'}));
end

function [x,g,pp,vr,parts]=com_setup40(c,P,k,sg)
% Matched static ellipsoid / ground cases. Directions of actual initial
% motion include horizontal, vertical, oblique, multi-obstacle and swing.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CENTER';o.tensionEnabled=true;
vr=zeros(3,1);if k==5,vr=[0;.5;0];end % tangent translating reference
pG=[0;0;3];n=size(c.A,1);d=zeros(n,1);d(1:3)=[.25;-.35;.15];d(4:6)=[.2;-.15;.1];d(10:13)=[.25;-.2;.15;.1];
if k==1,d(7:9)=[1;0;0];elseif k==2,d(7:9)=[0;0;-1];elseif k==3,d(7:9)=[.7;.5;.4];elseif k==4,d(7:9)=[-.4;.7;-.5];else,d(7:9)=[.5;0;0];end
z=d/norm(c.C*d)*c.R*sg;x=com_unchart40(z,pG,P,vr,c.d2t);
parts=obs([4;0;3],.4);if k==3||k==4
 p=parts;p.kind='ellipsoid';p.center=[0;4;4];p.R=[cosd(35) -sind(35) 0;sind(35) cosd(35) 0;0 0 1];p.params=struct('axes',[.4;.6;.3]);parts=p;if k==4,parts(2)=p;parts(2).center=[-4;0;2];end
elseif k==5,parts.center=[4;0;x(10)];
end
pp=makeplanes(x(1:19),P,G,parts,o);
if k==5
 % All separating planes exactly tangent to translating reference. Use a
 % common side plane for sphere and ground unchanged, not a moving plane.
 for j=1:3,pp(j).n=[-1;0;0];pp(j).support=parts.params.radius;end
end
ell=P.m*P.cableL/(P.m+P.mL);pl=struct('n',{},'c',{},'support',{},'body',{},'name',{},'offset',{},'rad',{});
for j=1:numel(pp)
 p=pp(j);if p.body==1,cs=ell-P.cableL;rs=G.droneSafetyRadius;elseif p.body==3,cs=ell;rs=G.loadSafetyRadius;else,cs=[ell-P.cableL ell];rs=G.cableSafetyRadius;end
 for l=1:numel(cs),w=p;w.offset=cs(l);w.rad=rs;pl(end+1)=w;end %#ok<AGROW>
end
% Place one actual obstacle or ground near the certified boundary by a
% common translation of the aircraft (ground case) or obstacle (side case).
% Fixed-plane certificate is then frozen for all subsequent periods.
g=com_plane_coeff40(c,pl);[~,s,h]=com_member40(x,c,g,P,vr);
if k==2
 idx=find(arrayfun(@(p)startsWith(p.name,'GROUND'),g));dz=min(h(idx))-.10*max(s,1e-10);x(10)=x(10)-dz;
else
 % Near the boundary using one shared obstacle shift along x or y. For
 % multiple obstacles leave them far enough; avoid changing normals.
 idx=find(arrayfun(@(p)startsWith(p.name,'OBS1_'),g));
 if k==1||k==5,dir=[-1;0;0];else,dir=[0;-1;0];end
 rates=arrayfun(@(p)p.n'*dir,g(idx))';idx2=idx(rates>1e-6);rates=rates(rates>1e-6);
 if ~isempty(idx2)
  shift=max(0,min((h(idx2)-.10*max(s,1e-10))./rates));parts(1).center=parts(1).center+shift*dir;
  for j=idx,g(j).c=g(j).c+shift*dir;end
  for j=1:numel(pp),if startsWith(pp(j).name,'OBS1_'),pp(j).c=pp(j).c+shift*dir;end,end
 end
end
end

function r=com_invariant40(P,H)
% The proof is constructive on a full-dimensional LOCAL motion chart.
% Continuous modes integrate continuously selected feedback; sampled modes
% recompute feedback every H and hold only that period. The nominal input
% changes each cycle; the actual applied input is the certified projection.
modes={'CT_RAW','CT_D2T','DT_RAW','DT_D2T'};rows=cell(0,23);audit=cell(0,15);bad=false;count=0;G=CBF_COMMON_GEOMETRY(P);o=opts();o.tensionEnabled=true;
for k=1:numel(modes)
 t=tic;c=com_cert40(P,H,modes{k});off=1000*toc(t);
 audit(end+1,:)={modes{k},H,c.R,c.rhoB,c.decay,off,c.R*norm(c.Ci(7:9,:),2),c.R*norm(c.Ci(7,:),2),c.R*norm(c.Ci(9,:),2),c.R*norm(c.Ci(1:3,:),2),min(c.margin),max(c.e*c.R),norm(c.Lmap),c.tf*c.R,c.ge}; %#ok<AGROW>
 for j=1:5
  [x,g,pp,vr]=com_setup40(c,P,j,.90);[mm,s0]=com_member40(x,c,g,P,vr);initial=min(mm);accepted=initial>=-1e-10;
  applied=0;minMem=initial;minPhys=inf;minTen=inf;maxRatio=0;maxTubeEx=-inf;maxInputEx=-inf;ms=0;maxDev=0;minGeom=inf;v0=com_chart40(x,P,vr,c.d2t);sEnd=s0;
  if accepted
   for l=1:60
    z=com_chart40(x,P,vr,c.d2t);s=norm(c.C*z);nom=[10*(-1)^l;cos(l);sin(l);.7*(-1)^l];if c.d2t,nom(1)=1000*nom(1);end
    tm=tic;[v,d]=com_select40(z,c,nom);[mem,~,hh]=com_member40(x,c,g,P,vr);ms=max(ms,1000*toc(tm));maxDev=max(maxDev,norm(d));minMem=min(minMem,min(mem));minGeom=min(minGeom,min(hh));
    oo=odeset('RelTol',1e-10,'AbsTol',1e-12);if c.dt,[~,Y]=ode45(@(~,y)com_rhs40(y,v,P,c.d2t),linspace(0,H,7),x,oo);else,[~,Y]=ode45(@(t,y)com_closed40(t,y,c,P,vr,nom),linspace(0,H,7),x,oo);end
    for i=1:size(Y,1)
     y=Y(i,:)';zy=com_chart40(y,P,vr,c.d2t);sy=norm(c.C*zy);vv=v;if ~c.dt,vv=com_select40(zy,c,nom);end
     [~,u]=com_rhs40(y,vv,P,c.d2t);gg=physical38(y(1:19),zeros(6,1),u,P,G,pp,o);minPhys=min(minPhys,min(gg));minTen=min(minTen,gg(end)+o.tensionMin);
     maxInputEx=max(maxInputEx,max([u-[20;1;1;1];[0;-1;-1;-1]-u]));
     maxTubeEx=max(maxTubeEx,max(cellfun(@(i)norm(zy(i)),c.ix)'-c.k*s));
     if ~c.dt,mm=com_member40(y,c,g,P,vr);minMem=min(minMem,min(mm));end
    end
    x=Y(end,:)';[mm,sEnd]=com_member40(x,c,g,P,vr);minMem=min(minMem,min(mm));
    target=exp(-c.decay*H);if c.dt,target=c.rhoB;end
    ratio=sEnd/max(s,1e-30);maxRatio=max(maxRatio,ratio-target);
    applied=l;count=count+1;
    if minMem< -1e-8||minPhys< -1e-8||maxTubeEx>1e-8||maxInputEx>1e-8||sEnd>target*s+1e-9,break;end
   end
   bad=bad||applied~=60||minMem< -1e-8||minPhys< -1e-8||maxTubeEx>1e-8||maxInputEx>1e-8||maxRatio>1e-3;
  end
  rows(end+1,:)={modes{k},j,H,accepted,initial,applied,s0/c.R,sEnd/c.R,minMem,minGeom,minPhys,minTen,maxRatio,maxTubeEx,maxInputEx,ms,maxDev,norm(v0(7:9)),norm(vr),c.R,c.rhoB,c.decay,max([g.a])}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&count==4*5*60,'scope','New directional rest-point joint invariant family, CT continuous / DT held RAW and D2T, all physical angles/positive tension/spheres/capsule/ground, fixed static planes, general changing body axis and cable swing within certified local chart. Certified input family projection is sufficient, not full-domain optimal; no global applicability or directed rounding/WCET.','cases',cell2table(rows,'VariableNames',{'Method','Case','H','Member','InitialMin','Applied','InitialRatio','FinalRatio','MinMembership','MinDirectionalReserve','MinPhysical','MinTensionN','ContractionExcess','TubeExcess','InputExcess','MaxFilterMs','MaxWitnessDeviation','InitialCOMSpeedError','ReferenceSpeed','MetricRadius','DTContraction','CTDecay','MaxLinearReserve'}),'audit',cell2table(audit,'VariableNames',{'Method','H','MetricRadius','DTContraction','CTDecay','OfflineMs','COMVelocityOuterRadius','VxOuterRadius','VzOuterRadius','AttitudeVectorOuterRadius','MinPhysicalBound','MaxInputFamilyHalfWidth','RestMapNorm','ThrustDeviationUpper','NonlinearGain'}));
end

function r=com_coverage40(P,H)
% Compare local certified motion authority with meaningful physical speeds.
% Outside this inner approximation is NOT proof of physical infeasibility.
% Use the SAME exact model with parameter changes before each run.
rows=cell(0,18);bad=false;G0=CBF_COMMON_GEOMETRY(P); %#ok<NASGU>
for mass=unique([.01 P.mL .30])
 Q=P;Q.mL=mass;
 for h=unique([.01 H .05])
  for mode={'CT_RAW','CT_D2T','DT_RAW','DT_D2T'}
   c=com_cert40(Q,h,mode{1});n=size(c.A,1);
   x=com_unchart40(zeros(n,1),[0;0;3],Q,zeros(3,1),c.d2t);o=opts();o.tensionEnabled=true;G=CBF_COMMON_GEOMETRY(Q);
   pl=com_planes40(x,Q,G,obs([4;0;3],.4),o);g=com_plane_coeff40(c,pl);isoA=max([g.a]);isoB=max([g.b]);
   for dir=[eye(3),[1;1;1]/sqrt(3)]
    z=zeros(n,1);z(7:9)=dir;cap=c.R/norm(c.C*z);s=c.R;
    rr=[g.a]*s+[g.b]*s^2;iso=isoA*s+isoB*s^2;
    % For physical velocities with all other motion coordinates zero.
    % This metric test alone is necessary for this particular set.
    inside=([.05 .2 .5 1]*norm(c.C*z)<=c.R);
    a=c.k(1)*c.R;q=c.k(4)*c.R;
    rows(end+1,:)={mode{1},mass,h,dir(1),dir(2),dir(3),cap,inside(1),inside(2),inside(3),inside(4),min(rr),max(rr),iso,1-min(rr)/max(iso,eps),2*asind(min(1,a)),asind(min(1,q)),min(c.margin)}; %#ok<AGROW>
    bad=bad||cap<=0||min(rr)<0||max(rr)>iso+1e-12||min(c.margin)<=0;
   end
  end
 end
end
r=struct('passed',~bad&&~isempty(rows),'scope','Certified local motion extent and directional vs uniform reserve, period and load mass changed between flights. Pure velocity slice and local chart caps; no claim outside set is impossible. No closed-loop HLC or general 3D coverage.','cases',cell2table(rows,'VariableNames',{'Method','LoadMass','H','DirX','DirY','DirZ','PureVelocityLimit','Member005','Member020','Member050','Member100','MinDirectionalReserve','MaxDirectionalReserve','UniformReserve','BestDirectionalReduction','BodyTiltTubeDeg','CableTiltTubeDeg','MinPhysicalBound'}));
end


function r=com_joint_boundary40(P,H)
% Exact joint tangent/second-order boundary obstruction: pure load ground
% h=0, hdot=0, and candidate cable energy E=cos(theta_max). At fixed state,
% both E_dot and pLoad_z_ddot are affine in actual thrust. Torque cannot
% change either instantaneous row. This does NOT prove physical collision
% is unavoidable when the auxiliary energy barrier is dropped.
G=CBF_COMMON_GEOMETRY(P);M=P.m+P.mL;mg=M*P.gravity;cl=P.m*P.cableL/(2*mg);
rows=cell(0,22);bad=false;conflicts=0;refConflict=false;oo=odeset('RelTol',1e-11,'AbsTol',1e-13);
for theta=[30 40 45 50 55]
 for az=[0 57 131]
  for tilt=[0 15 -15]
   for sgn=[-1 1]
    q=[sind(theta)*cosd(az);sind(theta)*sind(az);-cosd(theta)];
    qt=[cosd(theta)*cosd(az);cosd(theta)*sind(az);sind(theta)];
    speed=sqrt((cosd(theta)-cosd(60))/cl);qd=sgn*speed*qt;
    x=hover(P);axis=[-sind(az);cosd(az);0];x(1:4)=[cosd(tilt/2);axis*sind(tilt/2)];x(8:10)=[0;0;G.loadSafetyRadius];x(11:13)=zeros(3,1);x(14:16)=q;x(17:19)=cross(q,qd);
    E=-q(3)-cl*dot(qd,qd);[~,a]=CBF_COMMON_MODEL(x,zeros(4,1),P);b=a.b3;
    % Affine rows A*T+B>=0: cable energy, load ground second derivative,
    % and strictly positive tension as an input-dependent physical guard.
    A=[dot(b,qd)/mg;q(3)*dot(q,b)/M;-P.mL/M*dot(q,b)];
    B=[-qd(3);-P.gravity-P.m*P.cableL*dot(qd,qd)*q(3)/M;P.mL/M*P.m*P.cableL*dot(qd,qd)-.05];
    lo=zeros(3,1);hi=20*ones(3,1);
    for i=1:3
     if A(i)>1e-12,lo(i)=max(lo(i),-B(i)/A(i));elseif A(i)<-1e-12,hi(i)=min(hi(i),-B(i)/A(i));elseif B(i)<0,lo(i)=inf;end
    end
    solo=all(lo<=hi);joint=max(lo)<=min(hi);conflict=solo&&~joint;conflicts=conflicts+conflict;
    if theta==45&&az==0&&tilt==0&&sgn==-1,refConflict=conflict;end
    % Max common normalized instantaneous margin over the full thrust box,
    % exact finite scalar candidate set (endpoints and all row intersections).
    scale=max(1,abs(B)+20*abs(A));aa=A./scale;bb=B./scale;ts=[0;20];
    for i=1:3,for j=i+1:3,if abs(aa(i)-aa(j))>1e-12,t=(bb(j)-bb(i))/(aa(i)-aa(j));if t>=0&&t<=20,ts(end+1,1)=t;end;end;end;end %#ok<AGROW>
    mm=min(aa*ts'+bb,[],1);[rho,i]=max(mm);T=ts(i);u=[T;.3;-.4;.2];
    [dx,ax]=CBF_COMMON_MODEL(x,u,P);qdd=cross(dx(17:19),q)+cross(x(17:19),qd);ed=-qd(3)-2*cl*dot(qd,qdd);te=P.mL/M*(P.m*P.cableL*dot(qd,qd)-T*dot(q,ax.b3))-.05;
    err=max(abs([ed;ax.aLoad(3);te]-A*T-B));
    % One held candidate (not an exhaustive numerical search), short and
    % actual H. A negative initial derivative / second derivative rejects
    % the corresponding interval even if the H endpoint recovers.
    hh=min(H/2,1e-3);[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 hh H],x,oo);
    y=Y(2,:)';dy=Y(end,:)';e1=-y(16)-cl*norm(cross(y(17:19),y(14:16)))^2-cosd(60);eh=-dy(16)-cl*norm(cross(dy(17:19),dy(14:16)))^2-cosd(60);
    g1=y(10)-G.loadSafetyRadius;gh=dy(10)-G.loadSafetyRadius;
    bad=bad||abs(E-cosd(60))>1e-10||err>1e-9||(joint&&rho<-1e-9)||(~joint&&rho>1e-9);
    rows(end+1,:)={theta,az,tilt,sgn,H,ed,ax.aLoad(3),lo(1),hi(1),lo(2),hi(2),lo(3),hi(3),solo,joint,conflict,rho,T,e1,g1,eh,gh}; %#ok<AGROW>
   end
  end
 end
end
r=struct('passed',~bad&&refConflict&&conflicts>0,'scope','Exact raw thrust affine boundary rows for auxiliary cable energy, physical load ground, positive tension, arbitrary horizontal azimuth. Individual feasible vs joint infeasible counterexamples; same initial derivatives for RAW and any D2T thrust state. Negative first/second derivative excludes a held input for a whole interval. Does not show impossibility of physical safety without the auxiliary energy condition. ODE probes diagnostic only.','conflicts',conflicts,'cases',cell2table(rows,'VariableNames',{'CableTiltDeg','AzimuthDeg','BodyTiltDeg','SwingSign','H','EDotAtBest','GroundAccelAtBest','EnergyTLo','EnergyTHi','GroundTLo','GroundTHi','TensionTLo','TensionTHi','IndividuallyFeasible','JointFeasible','Conflict','MaxJointMargin','BestThrust','ShortEnergyGap','ShortGroundGap','EndEnergyGap','EndGroundGap'}));
end


function r=signed_ground41(P,H)
% Replay REV040 boundary states using the exact same parameters and geometry.
% A constant physical input is an existence witness, not the flight policy.
G=CBF_COMMON_GEOMETRY(P);M=P.m+P.mL;I=P.m*P.cableL;mg=M*P.gravity;
cl=I/(2*mg);rows=cell(0,25);bad=false;nc=0;np=0;nl=0;ni=0;
for theta=[30 40 45 50 55]
 for az=[0 57 131]
  for tilt=[0 15 -15]
   for sgn=[-1 1]
    d=[cosd(az);sind(az);0];ez=[0;0;1];ax=cross(ez,d);th=theta*pi/180;be=tilt*pi/180;
    q=sin(th)*d-cos(th)*ez;qt=cos(th)*d+sin(th)*ez;v=sgn*sqrt((cos(th)-.5)/cl);qd=v*qt;
    x=hover(P);x(1:4)=[cos(be/2);ax*sin(be/2)];x(8:10)=[0;0;G.loadSafetyRadius];x(14:16)=q;x(17:19)=cross(q,qd);
    [~,a]=CBF_COMMON_MODEL(x,zeros(4,1),P);b=a.b3;
    A=[dot(b,qd)/mg;q(3)*dot(q,b)/M;-P.mL/M*dot(q,b)];
    B=[-qd(3);-P.gravity-I*dot(qd,qd)*q(3)/M;P.mL/M*I*dot(qd,qd)-.05];
    [lo,hi,solo,joint]=thrust_interval41(A,B,0,20);conflict=solo&&~joint;nc=nc+conflict;
    % At h=hdot=0 a strictly negative acceleration for every bounded
    % thrust proves no C^1 trajectory with absolutely continuous velocity
    % can stay above the ground for a sufficiently short interval. The
    % strict uniform margin and state continuity are essential.
    maxAcc=max(B(2),B(2)+20*A(2));impossible=maxAcc < -1e-9;ni=ni+impossible;
    % For T=20, fixed body, exact planar motion: theta''=-20/I*sin(theta+be).
    % A first-exit bound uses |theta''|<=20/I, plus the sign of sin on tube.
    T=20;acc=T/I;Lth=th+min(0,v)*H-.5*acc*H^2;Uth=th+max(0,v)*H+.5*acc*H^2;
    if v<0&&v+acc*H<=0,Uth=th;end
    if v>0&&v-acc*H>=0,Lth=th;end
    cs=cos(max(abs([Lth Uth])));cb=cos(max(abs([Lth+be Uth+be])));
    wlo=max(0,abs(v)-acc*H);if v<0&&Lth+be>=0&&Uth+be<=pi,wlo=abs(v);end
    fmin=T*cb+I*wlo^2;amin=-P.gravity+cs*fmin/M;ten=P.mL/M*fmin;
    shortOK=cs>=.5&&cb>0&&amin>=0&&ten>=.05;
    % Stronger all-future sufficient condition for the same exact fixed
    % thrust/axis: conserved cable energy about -b bounds the entire cone.
    e=cos(th+be)-I*v^2/(2*T);cone=acos(max(-1,min(1,e)));cz=cos(cone+abs(be));
    longAcc=-P.gravity+T*e*cz/M;longAngle=e>0&&cone+abs(be)<=pi/3&&P.mL/M*T*e>=.05;
    % COM vertical acceleration is constant under this witness. Before the
    % COM has climbed enough to cover ALL cable directions, certify aLz>=0
    % using the inward swing sign and a global angular-acceleration bound.
    ell=I/M;vg=-ell*v*sin(th);ag=T*cos(be)/M-P.gravity;tc=NaN;bridge=-inf;
    if ag>0&&vg>=0&&v<0
     dist=ell*(1-cos(th));tc=2*dist/(vg+sqrt(vg^2+2*ag*dist));
     thlo=th+v*tc-.5*acc*tc^2;
     if thlo>=0&&thlo+be>=0&&th+be<=pi/2
      bridge=-P.gravity+cos(th)*(T*cos(max(abs([thlo+be th+be])))+I*v^2)/M;
     end
    end
    longOK=longAngle&&(longAcc>=0||bridge>=0);
    if conflict,np=np+shortOK;nl=nl+longOK;end
    [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,[T;0;0;0],P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
    zmin=min(Y(:,10)-G.loadSafetyRadius);qmin=min(-Y(:,16)-.5);odeAcc=inf;odeTen=inf;
    for k=1:size(Y,1)
     y=Y(k,:)';[~,aa]=CBF_COMMON_MODEL(y,[T;0;0;0],P);odeAcc=min(odeAcc,aa.aLoad(3));odeTen=min(odeTen,P.mL/M*(I*dot(aa.pTdot,aa.pTdot)-T*dot(y(14:16),aa.b3)));
    end
    if shortOK,bad=bad||zmin<-1e-9||qmin<-1e-9||odeAcc<amin-1e-8||odeTen<ten-1e-8;end
    bad=bad||(longOK&&impossible);
    rows(end+1,:)={theta,az,tilt,sgn,H,solo,joint,conflict,impossible,maxAcc,lo,hi,shortOK,longOK,amin,.5*amin*H^2,ten,longAcc,cone*180/pi,zmin,qmin,odeAcc,odeTen,tc,bridge}; %#ok<AGROW>
   end
  end
 end
end
r=struct('passed',~bad&&nc>0&&np>0&&ni>0,'scope','Exact REV040 replay. Uniform negative ground acceleration proves physical exclusion; fixed T=20 planar sign tube certifies physical one-hold, and conserved tilted-axis energy can certify indefinite ground-only safety. No general 3D recovery or numerical rounding proof.','conflicts',nc,'conflictShort',np,'conflictLong',nl,'physicalImpossible',ni,'cases',cell2table(rows,'VariableNames',{'CableTiltDeg','AzimuthDeg','BodyTiltDeg','SwingSign','H','IndividuallyFeasible','JointEnergyFeasible','EnergyConflict','AllInputGroundImpossible','MaxGroundAccel','JointTLo','JointTHi','PurePhysicalHold','GroundOnlyForever','GroundAccelLower','GroundEndLower','TensionLowerN','ForeverGroundAccelLower','AxisConeDeg','ODEGroundMin','ODECableAngleMin','ODEAccelMin','ODETensionMin','COMCaptureTime','BridgeAccelLower'}));
end

function [lo,hi,solo,joint]=thrust_interval41(A,B,l,h)
a=l*ones(size(A));b=h*ones(size(A));
for j=1:numel(A)
 if A(j)>1e-14,a(j)=max(a(j),-B(j)/A(j));elseif A(j)<-1e-14,b(j)=min(b(j),-B(j)/A(j));elseif B(j)<-1e-12,a(j)=inf;end
end
lo=max(a);hi=min(b);solo=all(a<=b+1e-11);joint=lo<=hi+1e-11&&isfinite(lo)&&isfinite(hi);
end

function [x,c]=kernel_setup41(P,G,H,az,beta,speed,kind,spin)
% All directions are world directions, no Z-first logic. Fixed axis is an
% explicit invariant submanifold, not a replacement of the 19-state model.
ez=[0;0;1];d=[cosd(az);sind(az);0];ax=cross(ez,d);b=sind(beta)*d+cosd(beta)*ez;
ex=cosd(beta)*d-sind(beta)*ez;ey=ax;M=P.m+P.mL;I=P.m*P.cableL;ell=I/M;
T0=1.35*M*P.gravity/cosd(beta);theta=60-abs(beta)-1;cc=cosd(theta);
q=-cosd(theta-3)*b+sind(theta-3)*ex;
qt=sind(theta-3)*b+cosd(theta-3)*ex;
% Nonzero azimuthal velocity makes conserved axial angular momentum useful.
qd=-.18*qt+spin*ey;L0=dot(b,cross(q,qd));kap=I*L0^2/(2*T0);
Emin=cc-kap/(1-cc^2);mon=1-2*kap*cc/(1-cc^2)^2;
E=-b'*q-I*norm(qd)^2/(2*T0);if mon<=0||E<Emin,error('CBF41:Design','Bad designed angular momentum case');end
vG=-speed*d-.15*ez;
if kind==2,vG=-speed*(d+ez)/sqrt(2);elseif kind==3,vG=-speed*d+.2*ey;end
pG=[0;0;4];n=d;
if kind==2,n=(d+ez)/sqrt(2);elseif kind==3,n=[d,(d+ey)/sqrt(2)];elseif kind==4,n=[d,-d];end
% Per-part common support for actual spheres/capsule, exact cone envelope.
n=[n,ez];offset=zeros(size(n,2),1);rho=.4*ones(size(offset));rho(end)=0;ac0=n'*(T0*b/M-P.gravity*ez);floorA=.5*max(0,ac0);
C=zeros(size(n));
for j=1:size(n,2)
 nj=n(:,j);a=cone_offset39(nj,ell-P.cableL,b,theta);f=cone_offset39(nj,ell,b,theta);
 offset(j)=min([a-G.droneSafetyRadius,min(a,f)-G.cableSafetyRadius,f-G.loadSafetyRadius]);
 if j==size(n,2),C(:,j)=zeros(3,1);else
  v=nj'*vG;D=0;if floorA(j)>0,D=max(0,-v)^2/(2*floorA(j));end
  C(:,j)=pG+(offset(j)-rho(j)-D-.08)*nj;
 end
end
c=struct('b',b,'T0',T0,'I',I,'M',M,'ell',ell,'L0',L0,'kap',kap,'cc',cc,'Emin',Emin,'mon',mon,'theta',theta,'H',H,'n',n,'C',C,'offset',offset,'rho',rho,'floorA',floorA,'G',G,'beta',beta,'Tmin',.05*M/(P.mL*cc));
x=hover(P);x(1:4)=[cosd(beta/2);sind(beta/2)*ax];x(8:10)=pG+ell*q;x(11:13)=vG+ell*qd;x(14:16)=q;x(17:19)=cross(q,qd);
end

function [mem,A,B,plain,meta]=kernel_rows41(x,c,P,dt)
[~,a]=CBF_COMMON_MODEL(x,[c.T0;0;0;0],P);q=x(14:16);qd=a.pTdot;E=-c.b'*q-c.I/(2*c.T0)*dot(qd,qd);z=c.b'*qd;ell=c.ell;
pG=x(8:10)-ell*q;vG=x(11:13)-ell*qd;g=sum(c.n.*(pG-c.C),1)'-c.rho+c.offset;v=c.n'*vG;
mem=[E-c.Emin;20-c.T0;c.T0-c.Tmin;c.mon;40-abs(c.beta)];plain=E-c.cc;
A=c.n'*c.b/c.M;B=-P.gravity*c.n(3,:)'-c.floorA;
for j=1:numel(v)
 if c.floorA(j)>1e-12,mem(end+1,1)=g(j)-max(0,-v(j))^2/(2*c.floorA(j));else,mem=[mem;g(j);v(j)];end %#ok<AGROW>
end
if dt
 % ||qd|| grows at most 20/I, even with centripetal acceleration.
 W=norm(qd)+20*c.H/c.I;D=20/c.I+W^2;zz=[z-D*c.H;z+D*c.H];
 A=[A;zz/c.T0];B=[B;-zz+(E-c.Emin)/c.H];
else
 A=[A;z/c.T0];B=[B;-z+4*(E-c.Emin)];
end
meta=struct('energy',E,'cableAxisDot',-c.b'*q,'momentumError',abs(dot(c.b,cross(q,qd))-c.L0),'axisError',norm(a.b3-c.b),'minPlane',min(g),'speed',v(1));
end

function [T,ok,mem,width,plain,meta]=kernel_select41(x,c,P,dt,nom)
[mem,A,B,plain,meta]=kernel_rows41(x,c,P,dt);[lo,hi,~,ok]=thrust_interval41(A,B,c.Tmin,20);width=hi-lo;
if ok,T=min(max(nom,lo),hi);else,T=NaN;end
end

function dx=kernel_rhs41(~,x,c,P,nom,tauz)
[T,ok]=kernel_select41(x,c,P,false,nom);assert(ok,'CBF41:KernelInterval');dx=CBF_COMMON_MODEL(x,[T;0;0;tauz],P);
end

function r=directional_kernel41(P,H)
% Conditional CT/DT joint theorem on fixed-axis manifold, not general flight.
% Whole thrust box intersected with exact geometry acceleration and signed
% energy rows; T0 witness is feasible whenever member. No local input box.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,23);bad=false;accepted=0;checked=0;gain=0;
for az=[0 67]
 for beta=[10 25]
  for speed=[.05 .2 .5 1]
   for kind=[1 2 3 4]
    for dt=[false true]
     [x,c]=kernel_setup41(P,G,H,az,beta,speed,kind,1.1);[T,ok,mem,width,plain,meta]=kernel_select41(x,c,P,dt,c.T0); %#ok<ASGLU>
     [~,A,B]=kernel_rows41(x,c,P,dt);w0=min(A*c.T0+B);member=min(mem)>=-1e-10&&w0>=-1e-10&&ok;init=min(mem);gain=gain+(member&&plain<0);done=0;mm=init;mp=inf;mt=inf;err=0;ms=0;wid=width;maxmod=0;v0=meta.speed;vf=v0;
     if member
      accepted=accepted+1;
      for k=1:ceil(1.0/H)
       nominal=c.T0+3*sin(k*.19);tauz=.1*cos(k*.21);tm=tic;[T,ok,mem,width]=kernel_select41(x,c,P,dt,nominal);ms=max(ms,1000*toc(tm));wid=min(wid,width);maxmod=max(maxmod,abs(T-nominal));
       if ~ok||min(mem)<-1e-7,bad=true;break;end
       if dt,f=@(~,y)CBF_COMMON_MODEL(y,[T;0;0;tauz],P);else,f=@(t,y)kernel_rhs41(t,y,c,P,nominal,tauz);end
       [~,Y]=ode45(f,linspace(0,H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
       for j=1:size(Y,1)
        y=Y(j,:)';tt=T;if ~dt,[tt,ok]=kernel_select41(y,c,P,false,nominal);bad=bad||~ok;end
        [~,aa]=CBF_COMMON_MODEL(y,[tt;0;0;tauz],P);[me,~,~,~,m]=kernel_rows41(y,c,P,dt);mm=min(mm,min(me));err=max([err,m.axisError,m.momentumError]);
        % Exact physical support of union for each fixed plane.
        q=y(14:16);pL=y(8:10);pQ=pL-P.cableL*q;dl=sum(c.n.*(pL-c.C),1)'-c.rho;dq=sum(c.n.*(pQ-c.C),1)'-c.rho;
        tv=P.mL/c.M*(c.I*norm(aa.pTdot)^2-tt*dot(q,aa.b3));mt=min(mt,tv);
        mp=min([mp;dl-G.loadSafetyRadius;dq-G.droneSafetyRadius;min(dl,dq)-G.cableSafetyRadius;aa.b3(3)-cosd(40);-q(3)-.5;tv-.05;tt;20-tt;1-abs(tauz)]);
       end
       x=Y(end,:)';[me,~,~,~,m]=kernel_rows41(x,c,P,dt);vf=m.speed;mm=min(mm,min(me));done=k;checked=checked+1;
       bad=bad||mm<-1e-7||mp<-1e-7||err>1e-7;
      end
     end
     method='CT_RAW';if dt,method='DT_RAW';end
     rows(end+1,:)={method,H,az,beta,speed,kind,member,init,w0,plain,c.Emin,c.L0,c.mon,done,mm,mp,mt,err,ms,wid,maxmod,v0,vf}; %#ok<AGROW>
    end
   end
  end
 end
end
r=struct('passed',~bad&&accepted>0&&checked>0,'scope','Constructive joint CT/DT invariant family: exact fixed thrust axis, conserved cable axial momentum, directional COM braking with initial horizontal approach, signed energy rows and full thrust box. All physical shapes, ground, angle, input, positive tension. Nonzero yaw torque allowed. Not arbitrary attitude/XY torques; no speed cap and fixed planes; no general D2T or WCET.','admitted',accepted,'cycles',checked,'improvedOverOrdinaryCone',gain,'cases',cell2table(rows,'VariableNames',{'Method','H','AzimuthDeg','BodyTiltDeg','ApproachSpeed','Scene','Member','InitialMin','WitnessRowMin','OrdinaryEnergyMargin','MomentumEnergyThreshold','AxialMomentum','MonotoneDerivative','Applied','MinMembership','MinPhysical','MinTensionN','InvariantIdentityError','MaxSelectMs','MinThrustIntervalWidth','MaxThrustCorrection','InitialPlaneSpeed','FinalPlaneSpeed'}));
end

function [h,v,A,b,Jerk,At,bt,names,ac]=directional_data41(x,P,H,pl)
% Fixed-plane geometry from the original model (true spheres + both cable
% capsule endpoints), pure angle functions. hddot=A*u+b exactly.
% Uniform jerk bounds over the full physical ZOH box, not sampled extrema.
M=P.m+P.mL;I=P.m*P.cableL;ell=I/M;J=P.J(:);q=x(14:16);om=x(5:7);
[dx,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);qd=d.pTdot;Q=x(1:4);a=Q(1);z=Q(2:4);R=(a*a-z'*z)*eye(3)+2*z*z'+2*a*[0 -z(3) z(2);z(3) 0 -z(1);-z(2) z(1) 0];ez=[0;0;1];b3=d.b3;bd=R*cross(om,ez);b2=R*(cross(dx(5:7),ez)+cross(om,cross(om,ez)));
Btau=R*[0 1/J(2) 0;-1/J(1) 0 0;0 0 0];
qa=-(eye(3)-q*q')*b3/I;qb=-norm(qd)^2*q;
pG=x(8:10)-ell*q;vG=x(11:13)-ell*qd;
W=norm(qd)+20*H/I;O=(norm(J.*om)+sqrt(3)*H)/min(J);Od=(sqrt(3)+max(J)*O^2)/min(J);Odd=2*max(J)/min(J)*O*Od;
Jq=20/I*(O+4*W)+W^3;Jb=Odd+3*O*Od+O^3;
h=[];v=[];A=[];b=[];Jerk=[];names={};ac=[];
for j=1:numel(pl)
 p=pl(j);n=p.n;h(end+1,1)=n'*(pG+p.offset*q-p.c)-p.support-p.rad;v(end+1,1)=n'*(vG+p.offset*qd);A(end+1,:)=[n'*(b3/M+p.offset*qa),zeros(1,3)];b(end+1,1)=n'*(-P.gravity*ez+p.offset*qb);Jerk(end+1,1)=20/M*O+abs(p.offset)*Jq;names{end+1,1}=p.name;ac(end+1,1)=1; %#ok<AGROW>
end
h=[h;b3(3)-cosd(40);-q(3)-.5];v=[v;bd(3);-qd(3)];A=[A;0 Btau(3,:);-qa(3) 0 0 0];b=[b;b2(3);-qb(3)];Jerk=[Jerk;Jb;Jq];names=[names;{'BODY_ANGLE';'CABLE_ANGLE'}];ac=[ac;.5;.5];
% Positive tension for every t in a raw hold. Unit directions, exact bound
% on chord changes; cable speed changes at most 20/I per second.
qdelta=H*norm(qd)+.5*20/I*H^2;bdelta=H*O;
At=[-P.mL/M*(q'*b3+min(2,qdelta+bdelta)) 0 0 0];bt=P.mL/M*I*max(0,norm(qd)-20*H/I)^2-.05;
end

function [A,b,mem]=directional_rows_build41(h,v,A0,b0,L,ac,H,dt)
% B=h-[-hdot]_+^2/(2a). CT point condition only. DT uses a lower
% acceleration over the hold, quadratic Bernstein enclosure and a
% piecewise-linear upper envelope of stopping reserve at the endpoint.
% No claim that B defines a jointly controlled invariant set globally.
s=max(0,-v);mem=h-s.^2./(2*ac);A=[];b=[];
if ~dt,A=(s./ac).*A0;b=v+(s./ac).*b0+4*mem;return;end
for j=1:numel(h)
 aj=A0(j,:);bj=b0(j)-L(j)*H;hj=h(j);vj=v(j);a=ac(j);
 % h(t) >= hj+vj*t+.5*(aj*u+bj)*t^2. On each subinterval, all
 % degree-2 Bernstein coefficients nonnegative imply physical safety.
 for k=0:3
  t0=k*H/4;t1=(k+1)*H/4;
  tt=[t0^2;t0*t1;t1^2]/2;tv=[t0;(t0+t1)/2;t1];A=[A;tt*aj];b=[b;hj+tv*vj+tt*bj]; %#ok<AGROW>
 end
 pA=.5*H^2*aj;pb=hj+H*vj+.5*H^2*bj;vA=H*aj;vb=vj+H*bj;
 % Range of the lower end velocity over the full physical input box.
 lo=[0;-1;-1;-1];hi=[20;1;1;1];wmin=vb+sum(min(vA.*lo',vA.*hi'));S=max(0,-wmin);
 A=[A;pA];b=[b;pb]; %#ok<AGROW>
 if S>0
  knots=linspace(0,S,9);for k=1:8
   sl=(knots(k)+knots(k+1))/(2*a);it=-knots(k)*knots(k+1)/(2*a);
   A=[A;pA+sl*vA];b=[b;pb+sl*vb-it]; %#ok<AGROW>
  end
 end
end
end

function r=directional_rows41(P,H)
% Same geometry/physical limits for both CT and DT, unrestricted raw box.
% Report point LP dual and certified DT row feasibility separately. A
% negative dual is only a proof that these sufficient rows are infeasible.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.tensionEnabled=true;o.planeMode='CLOSEST';sc=common_cases16(P);mg=(P.m+P.mL)*P.gravity;
for az=[0 67]
 d=[cosd(az);sind(az);0];for sp=[.05 .2 .5 1]
  x=hover(P);x(11:13)=sp*d;sc(end+1,:)={sprintf('speed_%g_az%d',sp,az),x,[mg;0;0;0],obs(x(8:10)+1.45*d,.4)}; %#ok<AGROW>
 end
end
% Include inward and outward pure-angle tests at identical angle/rate norm.
for sg=[-1 1]
 x=hover(P);x(14:16)=[sind(55);0;-cosd(55)];qd=sg*1.0*[cosd(55);0;sind(55)];x(17:19)=cross(x(14:16),qd);
 sc(end+1,:)={sprintf('cable_sign_%d',sg),x,[mg;0;0;0],obs([4;0;3],.4)}; %#ok<AGROW>
end
lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lo=[0;-1;-1;-1];hi=[20;1;1;1];S=[20;1;1;1];rows=cell(0,22);audit=cell(0,10);bad=false;accepted=0;
for k=1:size(sc,1)
 x=sc{k,2};nom=sc{k,3};parts=sc{k,4};pl=com_planes40(x,P,G,parts,o);tm=tic;[h,v,A0,b0,L,At,bt,nm,ac]=directional_data41(x,P,H,pl);datams=1000*toc(tm);
 for dt=[false true]
  tm=tic;[A,b,mem]=directional_rows_build41(h,v,A0,b0,L,ac,H,dt);
  if dt,A=[A;At];b=[b;bt];else
   [~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);A=[A;-P.mL/(P.m+P.mL)*dot(x(14:16),d.b3) 0 0 0];b=[b;P.mL/(P.m+P.mL)*P.m*P.cableL*norm(d.pTdot)^2-.05];
  end
  rowms=1000*toc(tm)+datams;[mu,ub,dg]=review_dual38(A,b,lo,hi,lp);[u,flag,qms]=review_qp38(A,b,lo,hi,nom,S,qp);member=min(mem)>=-1e-10;has=~isempty(u);phys=NaN;bm=NaN;err=NaN;jerkEx=NaN;corr=NaN;allOK=member&&has&&dt;method='CT_RAW';if dt,method='DT_RAW';end
  if has
   corr=norm((u-nom)./S);[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,21),x,odeset('RelTol',1e-11,'AbsTol',1e-13));phys=inf;jerkEx=-inf;err=0;
   for l=1:size(Y,1)
    t=H*(l-1)/(size(Y,1)-1);y=Y(l,:)';[hh,vv,AA,bb]=directional_data41(y,P,H,pl);acc=AA*u+bb;acc0=A0*u+b0;jerkEx=max(jerkEx,max(abs(acc-acc0)-L*t));
    [~,d]=CBF_COMMON_MODEL(y,u,P);ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(d.pTdot)^2-u(1)*dot(y(14:16),d.b3))-.05;phys=min([phys;hh;ten]);
    if dt
     hlow=h+t*v+.5*t^2*(A0*u+b0-L*H);vlow=v+t*(A0*u+b0-L*H);err=max([err;hlow-hh;vlow-vv]);
    end
    bm=min(hh-max(0,-vv).^2./(2*ac));
   end
   if dt,bad=bad||jerkEx>1e-7||err>1e-7;end
   if allOK,bad=bad||phys<-1e-7||bm<-1e-7;accepted=accepted+1;end
  end
  for j=1:numel(h),audit(end+1,:)={sc{k,1},method,nm{j},h(j),v(j),mem(j),ac(j),L(j),b0(j),A0(j,:)*nom+b0(j)};end %#ok<AGROW>
  [~,d]=CBF_COMMON_MODEL(x,nom,P);E=-x(16)-P.m*P.cableL/(2*mg)*norm(d.pTdot)^2-.5;
  rows(end+1,:)={sc{k,1},method,H,min(h),min(mem),member,E,mu,ub,dg,has,flag,allOK,phys,bm,jerkEx,err,corr,rowms,qms,rowms+qms,numel(b)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted>0,'scope','General 19-state full-domain raw input CT point directional-stop rows and DT affine whole-hold + endpoint stopping reserve. Exact hddot and uniform ZOH jerk bound, pure angles, positive tension, fixed true sphere/capsule planes. No common viability proof at all next states; one-hold only. CT held ODE is diagnostic, not CT invariance. LP dual excludes sufficient rows only.','acceptedDT',accepted,'cases',cell2table(rows,'VariableNames',{'Case','Method','H','PhysicalInitialMin','StopInitialMin','StopMember','OldCableEnergy','JointMargin','DualUpper','DualGap','Candidate','QPFlag','OneHoldCertificate','ODEPhysicalMin','ODEEndStopMin','JerkBoundExcess','ComparisonBoundExcess','ScaledCorrection','RowMs','QPms','TotalFilterMs','RowCount'}),'audit',cell2table(audit,'VariableNames',{'Case','Method','Constraint','h','hdot','DirectionalStop','DesignAcceleration','JerkUpper','DriftAccel','NominalAccel'}));
end

function a=bell_jet41(r0,r1,speed,Tf)
% f(r)=2772*r^5*(1-r)^5 integrates to one. The kth physical
% derivative of load acceleration is bounded by Leibniz products, not
% sampling. Coefficients are ordinary Taylor coefficients in physical t.
a=zeros(5,2);
for k=0:4
 z=[0 0];
 for j=0:k
  p=5-j;q=5-(k-j);c=2772*nchoosek(k,j)*factorial(5)/factorial(p)*factorial(5)/factorial(q)*(-1)^(k-j);
  term=[r0^p*(1-r1)^q,r1^p*(1-r0)^q];z=z+i18scale(term,c);
 end
 a(k+1,:)=speed/Tf^(k+1)/factorial(k)*z;
end
end

function [y,N]=normal_interval41(x,n)
% Interval formal-series normalization, at every base time in a cell.
% Tighten zero-order squared norm using true interval squares.
s=i18dot(x,x,n);s(1,:)=[0 0];
for j=1:3,v=x{j}(1,:);l=min(abs(v));if v(1)<=0&&v(2)>=0,l=0;end;s(1,:)=s(1,:)+[l^2,max(abs(v))^2];end
N=i18sqrt(s);y=cell(3,1);
for j=1:3
 z=zeros(n,2);
 for k=1:n
  v=x{j}(k,:);for l=2:k,term=i18mul(N(l,:),z(k+1-l,:));v=v-term([2 1]);end
  z(k,:)=i18div(v,N(1,:));
 end
 y{j}=z;
end
end

function out=flat_interval41(r0,r1,d,speed,Tf,P)
% Exact flat output p_L(t), full 19-state reconstruction; no small-angle
% model. Initial and final accelerations through snap of acceleration zero.
% Fixed heading chart is valid whenever normal_interval41 succeeds.
a=bell_jet41(r0,r1,speed,Tf);acc=cell(3,1);for j=1:3,acc{j}=i18scale(a,-d(j));end;acc{3}=acc{3}+i18const(P.gravity,5);
[q,eta]=normal_interval41(acc,5);F=cell(3,1);for j=1:3,q{j}=i18scale(q{j},-1);term=q{j}(3:5,:).*[2;6;12];F{j}=(P.m+P.mL)*acc{j}(1:3,:)-P.m*P.cableL*term(:,[2 1]);end
[b,T]=normal_interval41(F,3);hd={i18const(1,3);i18const(0,3);i18const(0,3)};[b2,~]=normal_interval41(i18cross(b,hd,3),3);b1=i18cross(b2,b,3);C={b1,b2,b};om=cell(3,1);Jom=cell(3,1);
for j=1:3
 k=mod(j,3)+1;l=mod(j+1,3)+1;col=C{k};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end
 om{j}=i18dot(C{l},dc,2);Jom{j}=P.J(j)*om{j};
end
gy=i18cross(om,Jom,1);tau=zeros(3,2);for j=1:3,tau(j,:)=P.J(j)*om{j}(2,:)+gy{j}(1,:);end
% p_L is monotone along d: displacement range uses exact beta integrals.
f=@(r)speed*Tf*(r*(1-betainc(r,6,6))+.5*betainc(r,7,6));s=[f(r0) f(r1)];pL=zeros(3,2);pQ=pL;for j=1:3,pL(j,:)=i18scale(s,d(j));if j==3,pL(j,:)=pL(j,:)+4;end;pQ(j,:)=pL(j,:)+i18scale(q{j}(1,:),-P.cableL);end
out=struct('q',{q},'eta',eta,'T',T,'b',{b},'cols',{C},'omega',{om},'tau',tau,'pL',pL,'pQ',pQ);
end

function [m,clear,detail]=flat_bound41(d,speed,Tf,P,G,N)
% Bounds on all physical quantities over every cell and terminal hover.
% A static plane normal -d protects the union; for sphere/ellipsoid with
% that support plane it is a valid sufficient separating constraint.
p0=[0;0;4];q0=[0;0;-1];pQ0=p0-P.cableL*q0;
base=max([d'*p0+G.loadSafetyRadius,d'*pQ0+G.droneSafetyRadius,max(d'*p0,d'*pQ0)+G.cableSafetyRadius]);
m=inf;clear=0;detail=[inf -inf inf inf inf inf -inf];
for k=1:N
 try
  a=flat_interval41((k-1)/N,k/N,d,speed,Tf,P);
 catch ME
  if any(strcmp(ME.identifier,{'CBFMethod:IntervalSqrt','CBFMethod:IntervalDenominator'})),m=-inf;clear=inf;return;else,rethrow(ME);end
 end
 g=min([a.pL(3,1)-G.loadSafetyRadius,a.pQ(3,1)-G.droneSafetyRadius,min(a.pL(3,1),a.pQ(3,1))-G.cableSafetyRadius]);
 body=a.b{3}(1,1)-cosd(40);cable=-a.q{3}(1,2)-.5;ten=P.mL*a.eta(1,1);tlo=a.T(1,1);thi=a.T(1,2);tau=max(abs(a.tau),[],'all');
 m=min([m;g;body;cable;ten-.05;tlo;20-thi;1-tau]);
 dl=0;dq=0;for j=1:3,v=i18scale(a.pL(j,:),d(j));dl=dl+v(2);v=i18scale(a.pQ(j,:),d(j));dq=dq+v(2);end
 clear=max(clear,max([dl+G.loadSafetyRadius,dq+G.droneSafetyRadius,max(dl,dq)+G.cableSafetyRadius])-base);
 detail=[min(detail(1),tlo),max(detail(2),thi),min(detail(3),g),min(detail(4),body),min(detail(5),cable),min(detail(6),ten),max(detail(7),tau)];
end
end

function [x,u]=flat_point41(t,d,speed,Tf,P)
r=min(1,max(0,t/Tf));a=flat_interval41(r,r,d,speed,Tf,P);R=zeros(3);om=zeros(3,1);q=zeros(3,1);qd=q;
for j=1:3
 for k=1:3,col=a.cols{j};R(k,j)=mean(col{k}(1,:));end
 om(j)=mean(a.omega{j}(1,:));q(j)=mean(a.q{j}(1,:));qd(j)=mean(a.q{j}(2,:));
end
v=.5*sqrt(1+trace(R));Q=[v;(R(3,2)-R(2,3))/(4*v);(R(1,3)-R(3,1))/(4*v);(R(2,1)-R(1,2))/(4*v)];
x=[Q;om;mean(a.pL,2);speed*(1-betainc(r,6,6))*d;q;cross(q,qd)];u=[mean(a.T(1,:));mean(a.tau,2)];
end

function r=flat_stop41(P,H)
% Offline continuous-time feasibility witnesses at realistic speeds. Each
% accepted trajectory reaches exact hover, with all constraints bounded
% analytically on the interval partition; no online trajectory optimization.
% Not a CBF or a ZOH certificate. Record the required obstacle clearance,
% not an assertion of optimal stopping distance or universal reachability.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,23);audit=cell(0,7);bad=false;accepted=0;errmax=0;
D=[1 0 0 0 1 1;0 1 0 0 1 1;0 0 1 -1 1 -1];D=D./vecnorm(D);p0=[0;0;4];
for j=1:size(D,2)
 d=D(:,j);
 for speed=[.05 .2 .5 1]
  ok=false;Tf=NaN;clear=NaN;detail=nan(1,7);m=NaN;ms=0;maxerr=NaN;initErr=NaN;endErr=NaN;best=inf;bestTf=NaN;
  for t=[.75 1 1.5 2 3 4 6 8]
   tm=tic;[m0,c0,v0]=flat_bound41(d,speed,t,P,G,64);ms=ms+1000*toc(tm);pass=m0>=0;
   audit(end+1,:)={j,speed,t,64,pass,m0,c0}; %#ok<AGROW>
   if pass
    if c0<best,best=c0;bestTf=t;end
    if ~ok,ok=true;Tf=t;clear=c0;detail=v0;m=m0;end
   end
  end
  if ok
   accepted=accepted+1;[x0,u0]=flat_point41(0,d,speed,Tf,P);[xf,uf]=flat_point41(Tf,d,speed,Tf,P);a=hover(P);a(8:10)=p0;a(11:13)=speed*d;b=a;b(8:10)=p0+.5*speed*Tf*d;b(11:13)=0;mg=(P.m+P.mL)*P.gravity;
   initErr=max(norm(x0-a),norm(u0-[mg;0;0;0]));endErr=max(norm(xf-b),norm(uf-[mg;0;0;0]));maxerr=0;
   for rr=[.1 .25 .5 .75 .9]
    t=rr*Tf;ee=1e-5*Tf;[x,u]=flat_point41(t,d,speed,Tf,P);xp=flat_point41(t+ee,d,speed,Tf,P);xm=flat_point41(t-ee,d,speed,Tf,P);dx=CBF_COMMON_MODEL(x,u,P);maxerr=max(maxerr,norm((xp-xm)/(2*ee)-dx,inf));
   end
   errmax=max(errmax,maxerr);bad=bad||initErr>1e-8||endErr>1e-8||maxerr>1e-4;
  end
  rows(end+1,:)={j,d(1),d(2),d(3),speed,H,ok,Tf,clear,best,bestTf,m,detail(1),detail(2),detail(3),detail(4),detail(5),detail(6),detail(7),initErr,endErr,maxerr,ms}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted>0,'scope','Exact variable-attitude CT flatness braking existence witness for pure velocity 0.05-1 m/s, full original model with pure angles, positive tension, thrust/torque, ground and fixed obstacle support plane. Leibniz polynomial and interval series enclosure (real arithmetic) over all time, exact terminal hover. Offline duration grid, no optimality, no ZOH or general state feedback guarantee.','accepted',accepted,'maxRhsError',errmax,'cases',cell2table(rows,'VariableNames',{'Direction','DirX','DirY','DirZ','Speed','ResearchH','Certified','ShortestCertifiedDuration','RequiredInitialPlaneGap','BestGridPlaneGap','BestGridDuration','MinPhysicalMargin','MinThrust','MaxThrust','MinGroundGap','MinBodyCosGap','MinCableCosGap','MinTensionN','MaxAbsTorque','InitialIdentityError','TerminalIdentityError','ModelRhsError','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Direction','Speed','Duration','Cells','Certified','PhysicalMargin','RequiredPlaneGap'}));
end


% ========================= REV042 =========================
function sc=cases42(P)
sc=common_cases16(P);mg=(P.m+P.mL)*P.gravity;
for az=[0 67]
 d=[cosd(az);sind(az);0];for sp=[.05 .2 .5 1]
  x=hover(P);x(11:13)=sp*d;sc(end+1,:)={sprintf('speed_%g_az%d',sp,az),x,[mg;0;0;0],obs(x(8:10)+1.45*d,.4)}; %#ok<AGROW>
 end
end
for sg=[-1 1]
 x=hover(P);x(14:16)=[sind(55);0;-cosd(55)];qd=sg*[cosd(55);0;sind(55)];x(17:19)=cross(x(14:16),qd);
 sc(end+1,:)={sprintf('cable_sign_%d',sg),x,[mg;0;0;0],obs([4;0;3],.4)}; %#ok<AGROW>
end
end

function [L,At,bt,Tr,Dr]=jerk_box42(x,P,H,pl,lo,hi,dynamic,T,Td,tight)
% Bound all actual held inputs in the specified closed box. Bounds use
% unit q, unit quaternion and exact original no-disturbance model.
M=P.m+P.mL;I=P.m*P.cableL;J=P.J(:);[~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);
if dynamic
 % Bernstein controls: T, T+H*Td/2, T+H*Td+.5*H^2*nu.
 c=[T,T+.5*H*Td,T+H*Td+.5*H^2*lo(1),T+H*Td+.5*H^2*hi(1)];
 Tr=[max(0,min(c)),min(20,max(c))];Dr=[min([Td,Td+H*lo(1)]),max([Td,Td+H*hi(1)])];
else,Tr=[lo(1),hi(1)];Dr=[0 0];end
Tm=Tr(2);Dm=max(abs(Dr));ta=norm(max(abs(lo(2:4)),abs(hi(2:4))));
W0=norm(d.pTdot);O=(norm(J.*x(5:7))+H*ta)/min(J);
W=W0+H*Tm/I;
if tight
 % |q x b|(s) <= |q0 x b0| + H sup|qdot| + H sup|omega|.
 % Integrate the bound on d|qdot|/dt, solve scalar inequality for sup.
 k=H^2*Tm/I;
 if k<1,W=min(W,(W0+H*Tm/I*(norm(cross(x(14:16),d.b3))+H*O))/(1-k));end
end
chi=min(1,norm(cross(x(14:16),d.b3))+H*(W+O));
if ~tight,chi=1;end
% Euler equation: ||omega_dot|| and ||omega_ddot|| for constant torque.
% Gyro bound uses exact component coefficients (J differences).
Jg=max(J)-min(J);Od=(ta+Jg*O^2)/min(J);Odd=2*Jg/min(J)*O*Od;
Jb=Odd+3*O*Od+O^3;
Jq=Dm/I*chi+Tm/I*(O+2*W+2*W*chi)+W^3;
L=zeros(numel(pl)+2,1);for j=1:numel(pl),L(j)=(Dm+Tm*O)/M+abs(pl(j).offset)*Jq;end
L(end-1:end)=[Jb;Jq];
% Tension lower, use both sides of signed coefficient correctly via T(s)
% Bernstein controls (RAW has just one). Lower speed follows |d|qdot|/dt|.
qd=H*W;bdel=H*O;coef=-P.mL/M*min(1,dot(x(14:16),d.b3)+min(2,qd+bdel));
base=P.mL/M*I*max(0,W0-H*Tm/I*chi)^2-.05;
if dynamic
 At=[0 0 0 0;0 0 0 0;.5*H^2*coef 0 0 0];bt=base+coef*[T;T+.5*H*Td;T+H*Td];
else,At=[coef 0 0 0];bt=base;end
end

function [A,b,mem,req]=compact42(h,v,A0,b0,L,ac,H,lo,hi,sub)
% Cubic Taylor lower and exact terminal monotone scalar threshold.
% On a cell [s,t] the cubic's Bernstein coefficients are its blossom;
% each has nonnegative coefficient of z=hddot(0). Collapse all such
% lower bounds to ONE row per physical scalar. No velocity secants.
mem=h-max(0,-v).^2./(2*ac);A=A0;b=b0;req=zeros(numel(h),1);
for j=1:numel(h)
 a=ac(j);hj=h(j);vj=v(j);l=L(j);aj=A0(j,:);
 zl=b0(j)+sum(min(aj.*lo',aj.*hi'));zu=b0(j)+sum(max(aj.*lo',aj.*hi'));
 F=@(z)hj+H*vj+.5*H^2*z-l*H^3/6-max(0,-(vj+H*z-l*H^2/2))^2/(2*a);
 impossible=false;r=-inf;
 for k=0:sub-1
  s=k*H/sub;t=(k+1)*H/sub;
  for m=0:3
   p=[repmat(s,1,3-m),repmat(t,1,m)];C=hj+vj*sum(p)/3-l*prod(p)/6;
   Z=(p(1)*p(2)+p(1)*p(3)+p(2)*p(3))/6;
   if Z>0,r=max(r,-C/Z);elseif C<0,impossible=true;end
  end
 end
 if F(zu)<0,impossible=true;
 elseif F(zl)<0
  % V=v+H*z-L*H^2/2; F=K+H*V/2-[-V]_+^2/(2*a).
  % Stable quadratic root in V, then map back to z. No iterative search.
  K=hj+.5*H*vj+l*H^3/12;
  if K>=0,V=-4*a*K/(sqrt((a*H)^2+8*a*K)+a*H);else,V=-2*K/H;end
  root=(V-vj+l*H^2/2)/H;
  r=max(r,root);
 end
 if impossible,A(j,:)=0;b(j)=-1;req(j)=inf;
 else
  if isinf(r)&&r<0,r=zl;end
  req(j)=r;b(j)=b0(j)-r;
 end
end
end

function [ok,err,phys,finalB,jerkEx,tenmin]=hold_audit42(x,P,H,pl,u,dyn,T,Td,h,v,A0,b0,L,ac)
% Independently integrate original model; this is a cross-check, not proof.
if dyn,z=[x;T;Td];rhs=@(~,y)com_rhs40(y,u,P,true);else,z=x;rhs=@(~,y)CBF_COMMON_MODEL(y,u,P);end
[t,Y]=ode45(rhs,linspace(0,H,31),z,odeset('RelTol',1e-11,'AbsTol',1e-13));
err=-inf;phys=inf;finalB=NaN;jerkEx=-inf;tenmin=inf;acc0=A0*u+b0;
for k=1:numel(t)
 y=Y(k,1:19)';if dyn,ut=[Y(k,20);u(2:4)];else,ut=u;end
 [hh,vv,AA,bb]=directional_data41(y,P,H,pl);acc=AA*ut+bb;tt=t(k);
 hl=h+tt*v+.5*tt^2*acc0-L*tt^3/6;vl=v+tt*acc0-.5*L*tt^2;
 err=max([err;hl-hh;vl-vv]);jerkEx=max([jerkEx;abs(acc-acc0)-L*tt]);
 [~,d]=CBF_COMMON_MODEL(y,ut,P);ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(d.pTdot)^2-ut(1)*dot(y(14:16),d.b3));
 tenmin=min(tenmin,ten);phys=min([phys;hh;ten-.05;ut-[0;-1;-1;-1];[20;1;1;1]-ut]);finalB=min(hh-max(0,-vv).^2./(2*ac));
end
ok=err<=1e-7&&jerkEx<=1e-7&&phys>=-1e-7&&finalB>=-1e-7;
end

function [A,b,mem,L,req]=build42(x,P,H,pl,h,v,A0,b0,ac,lo,hi,dyn,T,Td,tight)
[L,At,bt]=jerk_box42(x,P,H,pl,lo,hi,dyn,T,Td,tight);
[A,b,mem,req]=compact42(h,v,A0,b0,L,ac,H,lo,hi,4);A=[A;At];b=[b;bt];
end

function B=boxes42(lo,hi)
% Disjoint-interior partition of the COMPLETE physical box. Core plus
% six slabs, then split the thrust/nu coordinate. Not an online search.
B={};l=lo;h=hi;
for j=2:4
 a=l;b=h;b(j)=-.25;B(end+1,:)={a,b};l(j)=-.25; %#ok<AGROW>
 a=l;b=h;a(j)=.25;B(end+1,:)={a,b};h(j)=.25; %#ok<AGROW>
end
B(end+1,:)={l,h};C=B;B={};
for k=1:size(C,1)
 l=C{k,1};h=C{k,2};m=(l(1)+h(1))/2;a=h;a(1)=m;b=l;b(1)=m;B(end+1,:)={l,a};B(end+1,:)={b,h}; %#ok<AGROW>
end
end

function r=integrated_rows42(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);
lo=[0;-1;-1;-1];hi=[20;1;1;1];S=[20;1;1;1];rows=cell(0,20);audit=cell(0,12);bad=false;accepted=zeros(1,3);
for k=1:size(sc,1)
 x=sc{k,2};nom=sc{k,3};pl=com_planes40(x,P,G,sc{k,4},o);
 [h,v,A0,b0,L0,At,bt,names,ac]=directional_data41(x,P,H,pl);
 for mode=1:3
  tm=tic;
  if mode==1,[A,b,mem]=directional_rows_build41(h,v,A0,b0,L0,ac,H,true);A=[A;At];b=[b;bt];L=L0;req=nan(size(h));label='REV041';
  elseif mode==2,[A,b,mem,req]=compact42(h,v,A0,b0,L0,ac,H,lo,hi,4);A=[A;At];b=[b;bt];L=L0;label='INTEGRATED_SAME_L';
  else,[A,b,mem,L,req]=build42(x,P,H,pl,h,v,A0,b0,ac,lo,hi,false,0,0,true);label='INTEGRATED_TIGHT_L';end
  buildms=1000*toc(tm);[mu,ub,dg]=review_dual38(A,b,lo,hi,lp);[u,flag,qms]=review_qp38(A,b,lo,hi,nom,S,qp);
  member=min(mem)>=-1e-10;has=~isempty(u);cert=false;phys=NaN;endB=NaN;ex=NaN;je=NaN;ten=NaN;res=NaN;
  if has
   res=min(A*u+b);cert=member&&res>=-1e-10;
   if cert
    [ok,ex,phys,endB,je,ten]=hold_audit42(x,P,H,pl,u,false,0,0,h,v,A0,b0,L,ac);bad=bad||~ok;accepted(mode)=accepted(mode)+1;
   end
  end
  for j=1:numel(h),audit(end+1,:)={sc{k,1},label,names{j},h(j),v(j),mem(j),ac(j),L(j),L0(j),req(j),A0(j,:)*nom+b0(j),b0(j)};end %#ok<AGROW>
  rows(end+1,:)={sc{k,1},label,H,member,min(mem),mu,ub,dg,has,flag,cert,phys,endB,ex,je,ten,res,numel(b),buildms,qms}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted(2)>0,'scope','Same REV041a 18 states, old rows vs integrated cubic + monotone compact rows with identical jerk vs tighter full-box analytic jerk. Positive one-hold + endpoint certificate only; no recursive invariance. ODE cross-check. LP offline diagnostic.','counts',accepted,'cases',cell2table(rows,'VariableNames',{'Case','Method','H','Member','InitialB','LP','DualUpper','DualGap','Candidate','QPFlag','OneHold','ODEPhysicalMin','ODEEndB','LowerExcess','JerkExcess','TensionMin','RowResidual','Rows','BuildMs','QPms'}),'audit',cell2table(audit,'VariableNames',{'Case','Method','Constraint','h','hdot','B','a','Jerk','OldJerk','RequiredAccel','NominalAccel','Drift'}));
end

function r=dt_input_remainder42(P,H)
% RAW and D2T use matched states and geometry but different actuator hold.
% Independent initial thrust states include nonzero Td, and actual T=0.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;kernel_path24();
qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,24);audit=cell(0,12);bad=false;counts=zeros(2,3);
for k=1:size(sc,1)
 x=sc{k,2};un=sc{k,3};pl=com_planes40(x,P,G,sc{k,4},o);[h,v,Araw,braw,~,~,~,~,ac]=directional_data41(x,P,H,pl);
 for dyn=[false true]
  for variant=1:(1+2*dyn)
   T=mg;Td=0;label='RAW';lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=un;A0=Araw;b0=braw;
   if dyn
    label='D2T';if variant==2,Td=4;elseif variant==3,Td=-4;end
    if strcmp(sc{k,1},'zero_thrust')&&variant==1,T=0;end
    K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);
    if ~K.ok
     rows(end+1,:)={sc{k,1},label,variant,H,T,Td,min(h-max(0,-v).^2./(2*ac))>=-1e-10,false,false,0,false,['KERNEL_' K.status],inf,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,0,0,0}; %#ok<AGROW>
     continue
    end
    lo(1)=K.nu(1);hi(1)=K.nu(2);nom=[2*(un(1)-T-H*Td)/H^2;un(2:4)];b0=braw+Araw(:,1)*T;A0(:,1)=0;
   end
   S=max(abs(lo),abs(hi));S=max(S,1);nom=min(hi,max(lo,nom));
   tm=tic;[A,b,mem,L]=build42(x,P,H,pl,h,v,A0,b0,ac,lo,hi,dyn,T,Td,true);[u0,~,~]=review_qp38(A,b,lo,hi,nom,S,qp);fullms=1000*toc(tm);member=min(mem)>=-1e-10;uniform=~isempty(u0)&&min(A*u0+b)>=-1e-10;if uniform&&dyn,uniform=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u0(1));end
   % Candidate-specific hold checks (NO global infeasibility conclusion).
   tm=tic;best=[];cost=inf;bestL=[];source='NONE';rmin=NaN;seed=[nom,[nom(1);0;0;0],[0;0;0;0]];
   if ~dyn,seed(1,3)=mg;else,seed(1,3)=-Td/H;end
   if uniform,seed=[seed,u0];end
   for j=1:size(seed,2)
    u=min(hi,max(lo,seed(:,j)));[AA,bb,~,LL]=build42(x,P,H,pl,h,v,A0,b0,ac,u,u,dyn,T,Td,true);
    pass=min(AA*u+bb)>=-1e-10;if dyn,pass=pass&&CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1));end
    co=norm((u-nom)./S)^2;
    if pass&&co<cost,best=u;cost=co;bestL=LL;source='POINT_GATE';rmin=min(AA*u+bb);end
   end
   pointms=1000*toc(tm);point=~isempty(best);tm=tic;boxes=boxes42(lo,hi);nfeas=0;
   % Offline, complete-cover sufficient-row comparison. One QP per box.
   for j=1:size(boxes,1)
    l=boxes{j,1};hh=boxes{j,2};[AA,bb,~,LL]=build42(x,P,H,pl,h,v,A0,b0,ac,l,hh,dyn,T,Td,true);[u,fl,~]=review_qp38(AA,bb,l,hh,nom,S,qp);
    pass=~isempty(u)&&min(AA*u+bb)>=-1e-10;if pass&&dyn,pass=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1));end
    co=inf;if pass,co=norm((u-nom)./S)^2;nfeas=nfeas+1;if co<cost,best=u;cost=co;bestL=LL;source='PARTITION';rmin=min(AA*u+bb);end,end
    audit(end+1,:)={sc{k,1},label,variant,j,l(1),hh(1),pass,fl,co,max(LL),min(LL),numel(bb)}; %#ok<AGROW>
   end
   partms=1000*toc(tm);cert=member&&~isempty(best);phys=NaN;endB=NaN;ex=NaN;je=NaN;ten=NaN;endT=NaN;endTd=NaN;
   if cert
    [ok,ex,phys,endB,je,ten]=hold_audit42(x,P,H,pl,best,dyn,T,Td,h,v,A0,b0,bestL,ac);bad=bad||~ok;
    if dyn,endT=T+H*Td+.5*H^2*best(1);endTd=Td+H*best(1);else,endT=best(1);end
   end
   counts(1+dyn,:)=counts(1+dyn,:)+[member&&uniform,member&&point,cert];
   rows(end+1,:)={sc{k,1},label,variant,H,T,Td,member,uniform,point,nfeas,cert,source,cost,rmin,phys,endB,ex,je,ten,endT,endTd,fullms,pointms,partms}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&all(counts(:,3)>0),'scope','Full-box uniform and candidate-specific signed-state jerk bounds, plus OFFLINE complete box partition (14 QPs). RAW ZOH vs D2T polynomial hold with production thrust stopping kernel, all yaw torques free for comparison. D2T hddot has no nu coefficient. One-hold/terminal stopping reserve only; no recursive joint guarantee, no global nonlinear feasibility or WCET.','counts',counts,'cases',cell2table(rows,'VariableNames',{'Case','Method','Variant','H','T0','Td0','Member','UniformCandidate','PointCandidate','FeasibleCells','OneHold','Source','ScaledCost','RowResidual','ODEPhysicalMin','ODEEndB','LowerExcess','JerkExcess','TensionMin','EndT','EndTd','UniformMs','PointGateMs','OfflinePartitionMs'}),'audit',cell2table(audit,'VariableNames',{'Case','Method','Variant','Cell','Input1Lo','Input1Hi','Candidate','QPFlag','Cost','MaxJerk','MinJerk','Rows'}));
end

function r=ct_boundary42(P,H)
% Directional B point rows can be blind at zero speed. Compare necessary
% physical tangency at h=hdot=0 and a held-input diagnostic at 39 degrees.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;
for a=[39 40]
 x=hover(P);x(1:4)=[cosd(a/2);0;sind(a/2);0];sc(end+1,:)={sprintf('body_%d_zero_rate',a),x,[mg;0;1;0],obs([4;0;3],.4)}; %#ok<AGROW>
end
x=hover(P);x(14:16)=[sind(60);0;-cosd(60)];sc(end+1,:)={'cable_60_zero_rate',x,[mg;0;0;0],obs([4;0;3],.4)};
x=hover(P);x(10)=G.loadSafetyRadius;x(14:16)=[sind(55);0;-cosd(55)];sc(end+1,:)={'ground_boundary_55',x,[mg;0;0;0],obs([4;0;3],.4)};
qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lp=optimoptions('linprog','Display','none');lo=[0;-1;-1;-1];hi=[20;1;1;1];S=[20;1;1;1];rows=cell(0,16);audit=cell(0,9);bad=false;blind=0;impossible=0;
for k=1:size(sc,1)
 x=sc{k,2};nom=sc{k,3};pl=com_planes40(x,P,G,sc{k,4},o);[h,v,A0,b0,~,~,~,names,ac]=directional_data41(x,P,H,pl);
 [A,b,mem]=directional_rows_build41(h,v,A0,b0,zeros(size(h)),ac,H,false);
 [~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);at=[-P.mL/(P.m+P.mL)*dot(x(14:16),d.b3) 0 0 0];bt=P.mL/(P.m+P.mL)*P.m*P.cableL*norm(d.pTdot)^2-.05;A=[A;at];b=[b;bt];
 on=abs(h)<1e-12&abs(v)<1e-12;acc=A0*nom+b0;maxAcc=b0+sum(max(A0.*lo',A0.*hi'),2);badBoundary=on&maxAcc<-1e-8;impossible=impossible+any(badBoundary);
 blindRows=abs(v)<1e-12&vecnorm(A(1:numel(h),:),2,2)<1e-12&acc<-1e-8;blind=blind+any(blindRows);
 for j=1:numel(h)
  audit(end+1,:)={sc{k,1},names{j},h(j),v(j),mem(j),on(j),blindRows(j),acc(j),maxAcc(j)}; %#ok<AGROW>
 end
 for mode=1:2
  aa=A;bb=b;label='POINT_B';if mode==2,aa=[aa;A0(on,:)];bb=[bb;b0(on)];label='POINT_B_PLUS_BOUNDARY_TANGENCY';end
  [mu,ub,~]=review_dual38(aa,bb,lo,hi,lp);[u,fl,ms]=review_qp38(aa,bb,lo,hi,nom,S,qp);has=~isempty(u);ph=NaN;endB=NaN;minA=NaN;
  if has
   [~,~,ph,endB]=hold_audit42(x,P,H,pl,u,false,0,0,h,v,A0,b0,zeros(size(h)),ac);
   if any(on),minA=min(A0(on,:)*u+b0(on));if mode==2,bad=bad||minA<-1e-7;end,end
  end
  rows(end+1,:)={sc{k,1},label,H,min(h),min(mem),sum(on),sum(blindRows),any(badBoundary),mu,ub,has,fl,ph,endB,minA,ms}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&blind>0&&impossible>0,'scope','CT point B zero-rate degeneracy, necessary second-order tangency at exact physical boundary, all-input strict outward counterexample. Tangency row alone is NOT a sufficient CBF. Held-input ODE is diagnostic, not CT invariance.','cases',cell2table(rows,'VariableNames',{'Case','Method','H','MinPhysical','MinB','BoundaryRows','BlindRows','AllInputBoundaryImpossible','LP','DualUpper','Candidate','QPFlag','HeldPhysicalMin','HeldEndB','BoundaryAccelMin','QPms'}),'audit',cell2table(audit,'VariableNames',{'Case','Constraint','h','hdot','B','Boundary','Blind','NominalAccel','AllInputMaxAccel'}));
end

function D=directions42()
D=[1 0 0 0 1 1;0 1 0 0 1 1;0 0 1 -1 1 -1];D=D./vecnorm(D);
end

function r=flat_stop_refine42(P,H)
% Matched interval grid, finer resolution and durations (offline only).
% Keep the prior duration set so loss of a valid witness is visible.
G=CBF_COMMON_GEOMETRY(P);D=directions42();rows=cell(0,10);audit=cell(0,10);bad=false;npass=0;
for j=1:6
 for sp=[.05 .2 .5 1]
  best=[inf inf];bestT=[NaN NaN];bestM=[NaN NaN];
  for mode=1:2
   if mode==1,ts=[.75 1 1.5 2 3 4 6 8];N=64;else,ts=unique([.75:.25:4,6,8]);N=128;end
   for tf=ts
    tm=tic;[m,g]=flat_bound41(D(:,j),sp,tf,P,G,N);ok=m>=0&&isfinite(g);ms=1000*toc(tm);
    if ok&&g<best(mode),best(mode)=g;bestT(mode)=tf;bestM(mode)=m;end
    audit(end+1,:)={j,sp,H,mode,tf,N,ok,m,g,ms}; %#ok<AGROW>
   end
  end
  npass=npass+isfinite(best(2));bad=bad||(isfinite(best(1))&&best(2)>best(1)+1e-7);
  rows(end+1,:)={j,sp,H,bestT(1),best(1),bestM(1),bestT(2),best(2),bestM(2),best(1)-best(2)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&npass==24,'scope','REV041a CT exact flatness witnesses refined duration grid and interval subdivision. All-time real-arithmetic physical bounds and terminal hover. Offline comparison, not optimal stopping or feedback.','cases',cell2table(rows,'VariableNames',{'Direction','Speed','H','OldDuration','OldGap','OldMargin','RefinedDuration','RefinedGap','RefinedMargin','GapReduction'}),'audit',cell2table(audit,'VariableNames',{'Direction','Speed','H','Grid','Duration','Cells','Certified','PhysicalMargin','RequiredPlaneGap','OfflineMs'}));
end

function [x,U,tf,gap,ok]=flat_proposal42(d,sp,P,H,G)
% Candidate generation: first certifiable aligned duration from fixed grid.
% Add strictly positive 0.3m distance to the certified plane clearance.
x=[];U=[];tf=NaN;gap=inf;ok=false;
for t=[.75 1 1.5 2 3 4 6 8]
 N=ceil(t/H);tf=N*H;[m,gap]=flat_bound41(d,sp,tf,P,G,128);if m>0,ok=true;break;end
end
if ~ok,return;end
[x,~]=flat_point41(0,d,sp,tf,P);U=zeros(4,N);
for k=1:N,[~,uk]=flat_point41((k-.5)*H,d,sp,tf,P);U(:,k)=uk;end
end

function [parts,pl]=flat_env42(x,d,gap,P,G)
% Sphere behind a support plane, positioned so the common plane has the
% certified CT clearance plus 0.30m. Fixed plane -d, true spheres/capsule.
p=x(8:10);pQ=p-P.cableL*x(14:16);r=.4;
front=max([d'*p+G.loadSafetyRadius,d'*pQ+G.droneSafetyRadius,max(d'*p,d'*pQ)+G.cableSafetyRadius]);
co=p+d*(front-d'*p+gap+.30+r);parts=obs(co,r);o=opts();o.planeMode='CLOSEST';pl=com_planes40(x,P,G,parts,o);
for j=1:numel(pl),if startsWith(pl(j).name,'OBS'),pl(j).n=-d;pl(j).c=co;pl(j).support=r;end,end
end

function [mn,terminal,err,xf,U]=hold_flat42(x,U,d,sp,tf,P,H,pl,dyn)
% Actual held-model trajectory, not a sampled CT state reset.
% D2T: choose acceleration to match desired terminal thrust at each hold,
% clipped into production thrust kernel. It is a proposal, not a CBF.
N=size(U,2);mg=(P.m+P.mL)*P.gravity;mn=inf;err=0;z=x;if dyn,z=[x;mg;0];end
for k=1:N
 u=U(:,k);
 if dyn
  [~,ue]=flat_point41(k*H,d,sp,tf,P);K=CBF_REAL_D2T_INPUT_KERNEL(z(20),z(21),H,[0;20]);if ~K.ok,mn=-inf;terminal=inf;xf=z;return;end
  nu=min(K.nu(2),max(K.nu(1),2*(ue(1)-z(20)-H*z(21))/H^2));u(1)=nu;
  if ~CBF_REAL_D2T_INPUT_KERNEL(z(20),z(21),H,[0;20],nu),mn=-inf;terminal=inf;xf=z;return;end
  rhs=@(~,y)com_rhs40(y,u,P,true);
 else,rhs=@(~,y)CBF_COMMON_MODEL(y,u,P);end
 U(:,k)=u;[~,Y]=ode45(rhs,linspace(0,H,9),z,odeset('RelTol',1e-10,'AbsTol',1e-12));
 for l=1:size(Y,1)
  y=Y(l,1:19)';ut=u;if dyn,ut(1)=Y(l,20);end
  hh=directional_data41(y,P,H,pl);[~,a]=CBF_COMMON_MODEL(y,ut,P);ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(a.pTdot)^2-ut(1)*dot(y(14:16),a.b3));
  mn=min([mn;hh;ten-.05;ut-[0;-1;-1;-1];[20;1;1;1]-ut]);
 end
 z=Y(end,:)';ref=flat_point41(k*H,d,sp,tf,P);err=max(err,norm(z(1:19)-ref,inf));
end
xf=z;terminal=norm([z(2:7);z(11:13);z(14:15);z(17:19)]);if dyn,terminal=norm([terminal;z(20)-mg;z(21)]);end
end

function r=flat_stop_hold42(P,H)
% Compare CT-certified path with actual raw ZOH and quadratic thrust holds.
% ODE checks ONLY; nonzero terminal residual explicitly retained. This test
% does not declare held safety or indefinite capture from finite samples.
kernel_path24();G=CBF_COMMON_GEOMETRY(P);D=directions42();rows=cell(0,12);bad=false;n=0;
for j=1:6
 for sp=[.05 .2 .5 1]
  d=D(:,j);[x,U,tf,gap,ok]=flat_proposal42(d,sp,P,H,G);if ~ok,continue;end
  [~,pl]=flat_env42(x,d,gap,P,G);
  for dyn=[false true]
   tm=tic;[mn,term,e,xf,~]=hold_flat42(x,U,d,sp,tf,P,H,pl,dyn);ms=1000*toc(tm);label='RAW';if dyn,label='D2T';end
   n=n+1;bad=bad||any(isnan([mn,term,e]));rows(end+1,:)={j,sp,label,H,tf,gap,size(U,2),mn,term,e,norm(xf(11:13)),ms}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&n==48,'scope','48 matched hold-profile numerical replays of CT flatness proposal, real original state propagated without resetting. D2T uses actual production thrust kernel and carried T/Tdot. Sampled ODE only; terminal residual and unsafe cases recorded, no interval/recursive claim.','cases',cell2table(rows,'VariableNames',{'Direction','Speed','Method','H','Duration','CTGap','Steps','ODEPhysicalMin','TerminalMotionResidual','MaxCTStateError','TerminalSpeed','OfflineMs'}));
end

function r=braking_invariant42(P,H)
% Reuse REV035/036 analytic signed interval transition proof on new nominal
% variable-attitude braking plans. Offline attempt, no false certification
% if shooting/nominal hold/terminal entry/backward radius fails.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=24;none=struct([]);p0=[0;0;4];
c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);cc=improved_local_set(P,H,p0);D=directions42();rows=cell(0,15);audit=cell(0,10);bad=false;admitted=0;
% Four selected independent, practical initial states. Other CT witness
% directions are tested by flat_stop_hold42, not claimed certified here.
for k=1:4
 j=[1 1 2 4];j=j(k);sp=[.05 .2 .5 .5];sp=sp(k);d=D(:,j);[x,U,tf,gap,ok]=flat_proposal42(d,sp,P,H,G);
 if ~ok,rows(end+1,:)={j,sp,H,tf,false,'NO_CT_WITNESS',NaN,NaN,NaN,NaN,NaN,NaN,0,NaN,NaN};continue;end
 [parts,~]=flat_env42(x,d,gap,P,G);N=size(U,2);[Z,F]=plan_linear_map18(cc,N);Fi=pinv(F);S=[20;1;1;1];lo=[0;-1;-1;-1];hi=[20;1;1;1];tm=tic;
 % Correct nominal sampled flatness proposal for terminal motion only.
 % This numerical shooting stage has no safety guarantee; full box clipping.
 for it=1:12
  [xf,numOK]=flow_plan18(x,U,P,H);if ~numOK,break;end
  [nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);if nt&&ratio<.1,break;end
  delta=Fi*(-Z*chart(xf,x(8:10)));U=min(hi,max(lo,U+S.*reshape(delta,4,N)));
 end
 shootms=1000*toc(tm);[xf,numOK]=flow_plan18(x,U,P,H);ratio=inf;nt=false;if numOK,[nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);end
 status='NUMERIC_TERMINAL_REJECT';valid=false;dom=NaN;pos=NaN;vel=NaN;pm=NaN;maxms=NaN;steps=0;compilems=0;almax=NaN;
 if nt
  tm=tic;cache=feedback_nominal36(x,U,P,H,parts,o);status='NOMINAL_HOLD_REJECT';
  if cache.valid
   for dd=[.0001 .0005 .001]
    [a,status]=feedback_compile35(x,U,P,H,parts,o,c,b,dd,5*dd,cache);
    if a.valid,valid=true;dom=dd;break;end
   end
  end
  compilems=1000*toc(tm);
 end
 if valid
  admitted=admitted+1;pm=a.phys;Ci=a.C(:,:,1)\eye(19);pos=a.r(1)*norm(Ci(8:10,:),2);vel=a.r(1)*norm(Ci(11:13,:),2);maxms=0;almax=0;
  % Audit center and a velocity perturbation, then actual terminal feedback.
  for trial=1:2
   xx=x;if trial==2,e=zeros(19,1);e(11:13)=d;xx=xx+.5*a.r(1)*e/norm(a.C(:,:,1)*e);end
   for l=1:N+8
    tt=tic;
    if l<=N
     s=norm(a.C(:,:,l)*(xx-a.X(:,l)))/a.r(l);[u,al,yes,post]=feedback_select36(a,l,xx,a.U(:,l)+[.1;.02;-.01;0]);
    else
     [zz,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);s=norm(c.C*zz)/b.R;[u,up,al]=orbit_block_filter33(zz,c.u0,c,b);post=b.R-up;yes=ck&&s<=1&&up<=b.R;
    end
    ms=1000*toc(tt);maxms=max(maxms,ms);almax=max(almax,al);if ~yes,bad=true;break;end
    [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gmin=inf;
    for m=1:size(Y,1),y=Y(m,:)';pp=makeplanes(y,P,G,parts,o);gmin=min(gmin,min(gaps(y,zeros(6,1),u,P,G,pp,o)));end
    xx=Y(end,:)';if l<=N,ep=norm(a.C(:,:,l+1)*(xx-a.X(:,l+1)))/a.r(l+1);else,[zz,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);ep=norm(c.C*zz)/b.R;bad=bad||~ck;end
    bad=bad||ep>1+1e-6||gmin<-1e-7;steps=steps+1;audit(end+1,:)={j,sp,trial,l,s,ep,post,gmin,ms,al}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={j,sp,H,tf,valid,status,ratio,dom,pos,vel,pm,almax,steps,maxms,shootms+compilems}; %#ok<AGROW>
end
r=struct('passed',~bad&&admitted>0,'scope','Offline attempt at robust DT RAW braking funnel from flatness-derived variable-attitude holds, numerical shooting, signed interval maps and terminal hover invariant core (REV035/036). Valid positive-radius tubes only accepted; failure is not physical impossibility. Extended node-index invariant union if all inclusions hold. No D2T or CT robust funnel proof, general 3D recursion, directed rounding or WCET.','admitted',admitted,'cases',cell2table(rows,'VariableNames',{'Direction','Speed','H','Duration','Certified','Status','NumericTerminalRatio','Domain','EntryPositionOuterRadius','EntryVelocityOuterRadius','MinPhysicalBound','MaxNominalFraction','AuditSteps','MaxOnlineMs','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Direction','Speed','Trial','Step','StartRatio','EndRatio','PostReserve','ODEPhysicalMin','SelectMs','NominalFraction'}));
end

% REV043: exact-model directional joint certificates and separate audits.
function [u,info]=repair43(A,b,lo,hi,nom,S,qp,lp)
% Full input box; scale rows exactly as REV038 acceptance. LP only invoked
% if the original candidate is absent or has negative strict residual.
nom=min(hi,max(lo,nom));sc=max(1,abs(b)+abs(A)*max(abs(lo),abs(hi)));Z=A./sc;g=b./sc;
tm=tic;v=[];flag=1;
if all(Z*nom+g>=0),v=nom;else
 [z,~,flag]=quadprog(2*eye(4),-2*nom./S,-Z.*S',g,[],[],lo./S,hi./S,[],qp);
 if ~isempty(z)&&all(isfinite(z)),v=min(hi,max(lo,S.*z));end
end
qms=1000*toc(tm);rq=-inf;if ~isempty(v),rq=min(Z*v+g);end
old=flag>0&&rq>=-1e-10;u=[];eta=NaN;mu=NaN;lpms=0;status='NO_STRICT_WITNESS';
if ~isempty(v)&&flag>0&&rq>=0,u=v;eta=0;status='QP';else
 tm=tic;cc=(hi+lo)/2;dd=(hi-lo)/2;F=Z.*dd';gg=Z*cc+g;
 [w,~,lf]=linprog([zeros(4,1);-1],[-F ones(numel(g),1)],gg,[],[],[-ones(4,1);-inf],[ones(4,1);inf],lp);lpms=1000*toc(tm);
 if lf>0&&~isempty(w)&&all(isfinite(w))
  ul=min(hi,max(lo,cc+dd.*min(1,max(-1,w(1:4)))));rl=Z*ul+g;mu=min(rl);
  if mu>=0
   if isempty(v)||flag<=0,u=ul;eta=1;status='LP_WITNESS';else
    rr=Z*v+g;target=min(mu/2,1e-9);ii=rr<target;eta=0;
    if any(ii),den=rl(ii)-rr(ii);if any(den<=0),eta=1;else,eta=min(1,max(0,max((target-rr(ii))./den)));end,end
    u=(1-eta)*v+eta*ul;status='SEGMENT_REPAIR';
    if min(Z*u+g)<0,u=ul;eta=1;status='LP_WITNESS';end
   end
  end
 end
end
res=NaN;cost=NaN;if ~isempty(u),res=min(Z*u+g);cost=norm((u-nom)./S)^2;if res<0||any(u<lo)||any(u>hi),u=[];status='FINAL_REJECT';end,end
info=struct('old',old,'flag',flag,'rawResidual',rq,'lp',mu,'eta',eta,'res',res,'cost',cost,'qpms',qms,'lpms',lpms,'status',status);
end

function r=qp_feasible_repair43(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;kernel_path24();
qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lp=optimoptions('linprog','Display','none');rows=cell(0,19);bad=false;ct=0;
for k=1:size(sc,1)
 x=sc{k,2};pl=com_planes40(x,P,G,sc{k,4},o);[h,v,Araw,braw,~,~,~,~,ac]=directional_data41(x,P,H,pl);
 for dyn=[false true]
  for mode=1:2
   T=mg;Td=0;lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=sc{k,3};A0=Araw;b0=braw;
   if dyn,K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);assert(K.ok,'CBF43:Kernel','Hover thrust kernel failed');lo(1)=K.nu(1);hi(1)=K.nu(2);nom=[2*(nom(1)-T)/H^2;nom(2:4)];b0=braw+Araw(:,1)*T;A0(:,1)=0;end
   S=max(1,max(abs(lo),abs(hi)));[A,b,mem,L]=build42(x,P,H,pl,h,v,A0,b0,ac,lo,hi,dyn,T,Td,mode==2);
   [u,a]=repair43(A,b,lo,hi,nom,S,qp,lp);member=min(mem)>=-1e-10;cert=member&&~isempty(u);phys=NaN;endB=NaN;
   if cert&&dyn,cert=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1));end
   if cert,[ok,~,phys,endB]=hold_audit42(x,P,H,pl,u,dyn,T,Td,h,v,A0,b0,L,ac);bad=bad||~ok;ct=ct+1;end
   bad=bad||(isfinite(a.lp)&&a.lp>1e-8&&isempty(u));rows(end+1,:)={sc{k,1},dyn,mode,H,member,a.old,a.flag,a.rawResidual,a.lp,~isempty(u),a.status,a.eta,a.res,a.cost,cert,phys,endB,a.qpms,a.lpms}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&ct>0,'scope','Strict scaled row repair using full-box LP witness only when needed; convex segment, independent final hold audit. No claim of QP optimality after repair or feasibility for nonlinear physical set. RAW/D2T actual hold, all yaw free.','cases',cell2table(rows,'VariableNames',{'Case','Dynamic','Tight','H','Member','OldCandidate','QPFlag','RawScaledResidual','LPWitnessMargin','RepairedCandidate','Source','Eta','FinalScaledResidual','Cost','OneHold','ODEPhysicalMin','ODEEndB','QPms','LPms'}));
end

function [U,Q,B,W]=load_upper43(x,n,P,t,Tlo,Thi)
% All measurable T,tau in physical bounds (not a held-input assumption).
% Upper acceleration n'*aLoad on [0,t]; projected q and q.b intervals.
I=P.m*P.cableL;M=P.m+P.mL;[~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);q=x(14:16);W0=norm(d.pTdot);r=norm(P.J(:).*x(5:7));A=Thi/I;
B=min(2,(r*t+.5*sqrt(3)*t^2)/min(P.J));Q=min(2,W0*t+.5*A*t^2);chi0=norm(cross(q,d.b3));k=.5*A*t^2;
if k<1,Q=min(Q,(W0*t+k*(chi0+B))/(1-k));end
chi=min(1,chi0+Q+B);W=W0+A*t*chi;Wm=max(0,W0-A*t*chi);
c=dot(q,d.b3);cl=max(-1,c-Q-B);ch=min(1,c+Q+B);p=dot(n,q);pl=max(-1,p-Q);ph=min(1,p+Q);
S=[Tlo*cl,Tlo*ch,Thi*cl,Thi*ch];sl=min(S)-I*W^2;sh=max(S)-I*Wm^2;
U=-P.gravity*n(3)+max([sl*pl sl*ph sh*pl sh*ph])/M;
end

function [D,up]=necessary43(x,n,P,H,Tlo,Thi,N)
% Use endpoint bound on each absolute-time cell, not future state estimates.
% h(H)-h(0) <= v H + integral (H-s) A_upper(s) ds.
v=dot(n,x(11:13));up=0;
for j=1:N,t0=(j-1)*H/N;t1=j*H/N;A=load_upper43(x,n,P,t1,Tlo,Thi);up=up+A*(H*(t1-t0)-.5*(t1^2-t0^2));end
D=-v*H-up;
end

function r=directional_authority43(P,H)
% Exact local second derivative support and finite-time all-input upper.
sc=cases42(P);G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';rows=cell(0,13);bad=false;
for k=1:size(sc,1)
 x=sc{k,2};pl=com_planes40(x,P,G,sc{k,4},o);[h,v,A,b,~,~,~,names]=directional_data41(x,P,H,pl);
 for j=1:numel(h)
  lo=[0;-1;-1;-1];hi=[20;1;1;1];amin=b(j)+sum(min(A(j,:).*lo',A(j,:).*hi'));amax=b(j)+sum(max(A(j,:).*lo',A(j,:).*hi'));
  [~,d]=CBF_COMMON_MODEL(x,zeros(4,1),P);T=(P.m+P.mL)*P.gravity;fixed=b(j)+A(j,1)*T;dmin=fixed-sum(abs(A(j,2:4)));dmax=fixed+sum(abs(A(j,2:4)));
  rows(end+1,:)={sc{k,1},names{j},h(j),v(j),amin,amax,A(j,1),norm(A(j,2:4)),dmin,dmax,amax>=0,dmax>=0,norm(cross(x(14:16),d.b3))}; %#ok<AGROW>
  bad=bad||amin>amax+1e-12||dmin<amin-1e-9||dmax>amax+1e-9;
 end
end
r=struct('passed',~bad,'scope','Exact hddot support over full RAW box versus fixed current D2T thrust (nu absent in hddot). Local acceleration authority only, not viability. All geometry/angle rows from original 19-state model.','cases',cell2table(rows,'VariableNames',{'Case','Constraint','h','hdot','RAWMinAccel','RAWMaxAccel','ThrustCoeff','TorqueCoeffNorm','D2TMinAccel','D2TMaxAccel','RAWNonnegativePossible','D2TNonnegativePossible','CableAxisCross'}));
end

function r=stopping_distance43(P,H)
% Necessary load-plane gap lower bound for ALL bounded controls; separately
% constructive CT upper bound on sufficient full-geometry initial gap.
G=CBF_COMMON_GEOMETRY(P);D=directions42();rows=cell(0,11);audit=cell(0,8);bad=false;cert=0;
for j=1:size(D,2)
 d=D(:,j);n=-d;
 for sp=[.05 .2 .5 1 1.5]
  x=hover(P);x(8:10)=[0;0;4];x(11:13)=sp*d;necessary=0;besth=0;
  for t=unique([.01 H .05 .1 .15 .2 .3 .4 .5])
   [a,up]=necessary43(x,n,P,t,0,20,16);if a>necessary,necessary=a;besth=t;end
   % Vertices are only numerical cross-checks of the universal bound.
   excess=-inf;for k=1:4
    u=[20*mod(k,2);(-1)^k;(-1)^floor(k/2);0];[~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),[0 t],x,odeset('RelTol',1e-10,'AbsTol',1e-12));
    excess=max(excess,n'*(Y(end,8:10)'-x(8:10))-n'*x(11:13)*t-up);
   end
   bad=bad||excess>1e-7;audit(end+1,:)={j,sp,'UPRIGHT',t,a,up,excess,0}; %#ok<AGROW>
  end
  % Also compare a physically tilted/swinging initial state (no CT witness
  % inferred for these states). Same velocity and direction.
  z=x;z(1:4)=[cosd(8);0;sind(8);0];z(14:16)=[sind(20);0;-cosd(20)];z(17:19)=[0;.4;0];tilted=0;
  for t=unique([H .05 .1 .2 .3 .5]),[a,up]=necessary43(z,n,P,t,0,20,16);tilted=max(tilted,a);audit(end+1,:)={j,sp,'TILTED_SWING',t,a,up,NaN,0};end %#ok<AGROW>
  best=inf;tf=NaN;pm=NaN;
  for t=[1 1.5 2 2.5 3 4 5 6 8]
   [m,g]=flat_bound41(d,sp,t,P,G,128);if m>=0&&g<best,best=g;tf=t;pm=m;end
  end
  % full geometry sufficient gap >= necessary load-plane gap except that
  % initial front body vs load support differs. Convert to load gap first.
  p=x(8:10);pq=p-P.cableL*x(14:16);front=max([d'*p+G.loadSafetyRadius,d'*pq+G.droneSafetyRadius,max(d'*p,d'*pq)+G.cableSafetyRadius]);offset=front-d'*p-G.loadSafetyRadius;
  if isfinite(best),cert=cert+1;bad=bad||best+offset<necessary-1e-7;end
  rows(end+1,:)={j,sp,necessary,besth,tilted,best,offset,best+offset,tf,pm,isfinite(best)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&cert>0,'scope','All-input necessary initial load-plane distance from signed projection and angular-motion bounds; not physical contact certificate for arbitrary obstacle shape. Separate CT flat witness sufficient full-union fixed-plane gap from upright translating state only. Different initial tilted/swing states get lower bounds only. No optimal stopping claim.','cases',cell2table(rows,'VariableNames',{'Direction','Speed','NecessaryLoadGap','CriticalHorizon','TiltSwingNecessaryLoadGap','SufficientUnionGap','InitialLoadOffset','SufficientLoadGap','Duration','PhysicalMargin','CTWitness'}),'audit',cell2table(audit,'VariableNames',{'Direction','Speed','State','Horizon','NecessaryGap','AccelerationIntegralUpper','ODEExcess','Reserved'}));
end

function dx=actual43(~,x,u,P,dyn)
if dyn,dx=[CBF_COMMON_MODEL(x(1:19),[x(20);u(2:4)],P);x(21);u(1)];else,dx=CBF_COMMON_MODEL(x,u,P);end
end

function r=d2t_authority43(P,H)
% Upright at rest angularly: T(t)=a*t^p leading term, fixed nonzero
% horizontal torque. Exact load displacement leading order 2p+6.
I=P.m*P.cableL;M=P.m+P.mL;rows=cell(0,9);bad=false;
for az=[0 67]
 d=[cosd(az);sind(az);0];b2=12*d;tau=[-P.J(1)*b2(2);P.J(2)*b2(1);0];
 for p=0:2
  if p==0,a=M*P.gravity;x=hover(P);u=[a;tau];dyn=false;elseif p==1,a=15;x=[hover(P);0;a];u=[0;tau];dyn=true;else,a=150;x=[hover(P);0;0];u=[2*a;tau];dyn=true;end
  order=2*p+6;coef=a^2*12/(2*I*M*(p+3)*(p+4)*(2*p+5)*(2*p+6));
  for t=unique([.01 .02 .04 .08 min(H,.08)])
   [~,Y]=ode45(@(s,y)actual43(s,y,u,P,dyn),[0 t],x,odeset('RelTol',1e-12,'AbsTol',1e-18));
   actual=d'*(Y(end,8:10)'-x(8:10));lead=coef*t^order;ratio=actual/lead;
   % At small t, leading coefficient agrees; finite t is not exact.
   bad=bad||(t<=.02&&abs(ratio-1)>.05);rows(end+1,:)={az,p,t,order,coef,actual,lead,ratio,p==0}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad,'scope','Exact local asymptotic order for upright horizontal load response to constant torque and T(t) leading power p=0,1,2: displacement order 6,8,10. Zero-T starts violate positive initial tension and are mathematical authority probes only. ODE asymptotic check, not a safety certificate.','cases',cell2table(rows,'VariableNames',{'Azimuth','ThrustPower','Time','PositionOrder','Coefficient','ODEDisplacement','LeadingTerm','Ratio','PositiveInitialTension'}));
end

function [x,c]=joint_setup43(P,G,H,az,beta,speed,kind,dyn,dt)
% Reference direction is fixed, actual b3 need NOT be fixed. Full physical
% cone of initial orientations, angular momentum, cable swing and velocity.
ez=[0;0;1];d=[cosd(az);sind(az);0];ey=cross(ez,d);br=sind(beta)*d+cosd(beta)*ez;cap=7;rel=25;I=P.m*P.cableL;M=P.m+P.mL;ell=I/M;
T0=1.3*M*P.gravity/cosd(beta+cap);Vmax=.6;Tlo=T0-Vmax;Thi=T0+Vmax;cc=cosd(rel);W=sqrt(2*T0*(1-cc)/I);R=.04;k=min(1/H,1/R);gamma=.5*(1/min(P.J)-1/max(P.J));alpha=k*H;
rho=1-alpha+gamma*H*R*(1+alpha+alpha^2/3);assert(rho<1,'CBF43:BodyRho','Body contraction failed');
if dt,Cb=(H*(1-alpha/2)+gamma*H^2*R*(.5+alpha/3+alpha^2/12))/min(P.J)/(1-rho);else,Cb=1/(k*min(P.J));end
kap=.25/H;aa=kap*H;Mt=[1-aa+.5*aa^2,aa-aa^2;.5*aa^2,1-aa-aa^2];rhoT=max([abs(Mt(1,1))+2*abs(Mt(2,1)),(abs(Mt(1,2))+2*abs(Mt(2,2)))/2]);
if dt,Ct=W/T0*H/(1-rhoT);else,Ct=2*W/(T0*kap);end
n=d;if kind==2,n=[d,(d+.35*ey)/norm(d+.35*ey)];elseif kind==3,n=[d,-d];end;n=[n,ez];off=zeros(size(n,2),1);A=off;C=zeros(size(n));rhoObs=.4*ones(size(off));rhoObs(end)=0;
% cone_offset39(n,-1,br,cap) = min n'*b for b in reference cap.
for j=1:numel(off)
 nj=n(:,j);m=cone_offset39(nj,-1,br,cap);A(j)=min(Tlo*m,Thi*m)/M-P.gravity*nj(3);A(j)=.8*A(j);
 f=cone_offset39(nj,ell,br,rel+cap);g=cone_offset39(nj,ell-P.cableL,br,rel+cap);off(j)=min([f-G.loadSafetyRadius,g-G.droneSafetyRadius,min(f,g)-G.cableSafetyRadius]);
end
pG=[0;0;4];vG=-speed*d-.1*ez;theta=beta+2;b=sind(theta)*d+cosd(theta)*ez;e=cosd(theta)*d-sind(theta)*ez;q=-cosd(12)*b+sind(12)*e;qd=-.15*(sind(12)*b+cosd(12)*e)+.3*ey;
x=hover(P);x(1:4)=[cosd(theta/2);sind(theta/2)*ey];l=.0015*[.6;-.8;.4];x(5:7)=l./P.J(:);x(8:10)=pG+ell*q;x(11:13)=vG+ell*qd;x(14:16)=q;x(17:19)=cross(q,qd);
if dyn,x=[x;T0+.12;-.2];end
for j=1:numel(off)
 if j<numel(off),v=n(:,j)'*vG;den=A(j);if den<=0,den=1;end;gap=max(0,-v)^2/(2*den)+.08;C(:,j)=pG+(off(j)-rhoObs(j)-gap)*n(:,j);end
end
c=struct('br',br,'cap',cap,'rel',rel,'I',I,'M',M,'ell',ell,'T0',T0,'Tlo',Tlo,'Thi',Thi,'Vmax',Vmax,'cc',cc,'W',W,'R',R,'k',k,'Cb',Cb,'Ct',Ct,'kap',kap,'rhoT',rhoT,'H',H,'dyn',dyn,'dt',dt,'n',n,'off',off,'A',A,'C',C,'rhoObs',rhoObs,'G',G,'beta',beta);
end

function [mem,m]=joint_member43(x,c,P)
[~,a]=CBF_COMMON_MODEL(x(1:19),zeros(4,1),P);q=x(14:16);l=P.J(:).*x(5:7);r=norm(l);angle=acos(max(-1,min(1,c.br'*a.b3)));E=-a.b3'*q-c.I*norm(a.pTdot)^2/(2*c.T0);V=0;
if c.dyn,e=x(20)-c.T0;V=abs(e)+2*abs(e+x(21)/c.kap);end
vG=x(11:13)-c.ell*a.pTdot;pG=x(8:10)-c.ell*q;h=sum(c.n.*(pG-c.C),1)'-c.rhoObs+c.off;v=c.n'*vG;den=c.A;den(den<=0)=1;gap=h-max(0,-v).^2./(2*den);
mem=[c.R-r;deg2rad(c.cap)-angle-c.Cb*r;E-c.cc-c.Cb*r-c.Ct*V;c.Vmax-V;c.A;gap;c.Tlo;20-c.Thi;deg2rad(40-c.beta-c.cap);deg2rad(60-c.beta-c.cap-c.rel);P.mL/c.M*c.Tlo*c.cc-.05];
% A>0 is a DESIGN condition, not inferred from a simulated state.
m=struct('l',l,'r',r,'V',V,'E',E,'energySlack',E-c.cc-c.Cb*r-c.Ct*V,'angle',angle,'h',h,'v',v,'gap',gap,'b',a.b3);
end

function [u,mem,m]=joint_witness43(x,c,P,nom)
[mem,m]=joint_member43(x,c,P);tau=-c.k*m.l;
if c.dyn,e=x(20)-c.T0;nu=-c.kap^2*e-2*c.kap*x(21);u=[nu;tau];else
 % CT raw: reserve derivative >= -kE*reserve. DT raw selection handled by gate.
 if c.dt,T=c.T0;else,amp=min(c.Vmax,max(0,m.energySlack)*4*c.T0/c.W);T=min(c.T0+amp,max(c.T0-amp,nom(1)));end
 u=[T;tau];
end
end

function [ok,res]=joint_gate43(x,u,c,P,m)
% Convex sufficient gate for a whole held input. Exact witness exists for
% every member by body and thrust contraction inequalities (see note).
H=c.H;[r1,travel]=body_upper39(m.l,u(2:4),P,H);bBudget=c.Cb*m.r-travel-c.Cb*r1;
res=[c.R-r1;bBudget;1-abs(u(2:4))];
if c.dyn
 e=x(20)-c.T0;Td=x(21);nu=u(1);e1=e+H*Td+.5*H^2*nu;Td1=Td+H*nu;z=e+Td/c.kap;z1=e1+Td1/c.kap;
 eB=[e,e+.5*H*Td,e1];zB=[z,z+.5*H*(Td+nu/c.kap),z1];Vpath=max(abs(eB)+2*abs(zB));V1=abs(e1)+2*abs(z1);
 res=[res;c.Vmax-Vpath;c.Ct*(m.V-V1)-H*c.W/c.T0*Vpath];
else,res=[res;u(1)-c.Tlo;c.Thi-u(1);m.energySlack-H*c.W/c.T0*abs(u(1)-c.T0)];end
ok=min(res)>=-2e-12; % roundoff tolerance for numerical audit; theorem uses >=0.
end

function dx=joint_ct43(t,x,c,P,nom)
[u,~,~]=joint_witness43(x,c,P,nom);dx=actual43(t,x,u,P,c.dyn);
end

function [mn,ten]=joint_phys43(x,T,c,P)
[~,a]=CBF_COMMON_MODEL(x(1:19),[T;0;0;0],P);q=x(14:16);ten=P.mL/c.M*(c.I*norm(a.pTdot)^2-T*q'*a.b3);
qpos=a.pDrone;lpos=a.pLoad;g=min([c.n'*(qpos)-sum(c.n.*c.C,1)'-c.rhoObs-c.G.droneSafetyRadius,c.n'*(lpos)-sum(c.n.*c.C,1)'-c.rhoObs-c.G.loadSafetyRadius,min(c.n'*qpos,c.n'*lpos)-sum(c.n.*c.C,1)'-c.rhoObs-c.G.cableSafetyRadius],[],2);
mn=min([g;a.b3(3)-cosd(40);-q(3)-.5;ten-.05;T;20-T]);
end

function r=body_cable_joint43(P,H)
% Analytic joint invariant set with varying body direction; CT/DT RAW and
% CT/DT D2T. Not a generic viability kernel or a speed-bounded controller.
G=CBF_COMMON_GEOMETRY(P);kernel_path24();rows=cell(0,19);bad=false;count=zeros(2,2);steps=0;
for az=[0 67]
 for sp=[.05 .2 .5 1 1.5]
  for kind=1:3
   for dyn=[false true]
    for dt=[false true]
     [x,c]=joint_setup43(P,G,H,az,20,sp,kind,dyn,dt);[mem,m]=joint_member43(x,c,P);member=min(mem)>=0&&all(c.A>0);init=min(mem);mp=inf;mm=init;mt=inf;done=0;maxms=0;maxfrac=0;maxTurn=0;b0=m.b;minGate=inf;speedEnd=norm(x(11:13));
     if member
      count(1+dyn,1+dt)=count(1+dyn,1+dt)+1;
      for j=1:max(1,ceil(.5/H))
       tm=tic;nom=[c.T0+sin(.3*j);.2*sin(.2*j);.2*cos(.3*j);.1];[u,mem,m]=joint_witness43(x,c,P,nom);if min(mem)<-1e-7,bad=true;break;end
       if dt
        [ok,res]=joint_gate43(x,u,c,P,m);if ~ok,bad=true;break;end
        % Test one joint feasible line toward a nominal input; no axis priority.
        if dyn,nom(1)=u(1)+10*sin(.3*j);end
        frac=0;for a=[1 .5 .25 .125 .0625 .03125 .015625]
         w=u+a*(nom-u);[yes,rr]=joint_gate43(x,w,c,P,m);if yes,u=w;res=rr;frac=a;break;end
        end
        maxfrac=max(maxfrac,frac);minGate=min(minGate,min(res));
        if dyn,if ~CBF_REAL_D2T_INPUT_KERNEL(x(20),x(21),H,[0;20],u(1)),bad=true;break;end,end
        f=@(t,y)actual43(t,y,u,P,dyn);
       else,f=@(t,y)joint_ct43(t,y,c,P,nom);end
       maxms=max(maxms,1000*toc(tm));[~,Y]=ode45(f,linspace(0,H,7),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
       for l=1:size(Y,1)
        y=Y(l,:)';if dyn,T=y(20);elseif dt,T=u(1);else,w=joint_witness43(y,c,P,nom);T=w(1);end
        [p,ten]=joint_phys43(y,T,c,P);mp=min(mp,p);mt=min(mt,ten);[me,meta]=joint_member43(y,c,P);if ~dt,mm=min(mm,min(me));end;maxTurn=max(maxTurn,acos(max(-1,min(1,b0'*meta.b))));
       end
       x=Y(end,:)';me=joint_member43(x,c,P);mm=min(mm,min(me));bad=bad||mp< -1e-7||mm< -1e-7;done=done+1;speedEnd=norm(x(11:13));
      end
     end
     steps=steps+done;rows(end+1,:)={az,sp,kind,dyn,dt,H,member,init,min(c.A),c.Cb,c.Ct,done,mm,mp,mt,rad2deg(maxTurn),speedEnd,maxfrac,maxms}; %#ok<AGROW>
    end
   end
  end
 end
end
r=struct('passed',~bad&&all(count(:)>0),'scope','NEW constructive varying-axis joint invariant kernel: body angular-travel budget, cable energy relative to actual b3, D2T thrust-error budget, fixed directional COM braking and full spheres/capsule/ground. CT and DT distinct witnesses, arbitrary initial 3-axis momentum within bounds. Positive acceleration in every fixed plane is required; no speed limit or arbitrary obstacle coverage; ideal exact model, real arithmetic. ODE is audit only.','counts',count,'steps',steps,'cases',cell2table(rows,'VariableNames',{'Azimuth','Speed','Scene','Dynamic','Discrete','H','Member','InitialReserve','MinDirectionalAccel','BodyBudgetCoeff','ThrustBudgetCoeff','Cycles','MinMembership','MinPhysical','MinTension','ActualAxisTravelDeg','EndLoadSpeed','MaxNominalFraction','MaxSelectMs'}));
end

function r=dt_recursive43(P,H)
% Diagnostic only: repeatedly enforce REV042 B membership, same fixed
% separating planes, carry actual state/thrust. A failure is not proof of
% physical impossibility. New joint theorem is separately tested above.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;kernel_path24();qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lp=optimoptions('linprog','Display','none');rows=cell(0,10);audit=cell(0,12);bad=false;accepted=0;
for k=1:size(sc,1)
 for dyn=[false true]
  x=sc{k,2};pl=com_planes40(x,P,G,sc{k,4},o);if dyn,x=[x;mg;0];end;done=0;status='HORIZON_COMPLETE';m0=NaN;minB=inf;minPhys=inf;maxms=0;
  for j=1:12
   [h,v,A0,b0,~,~,~,~,ac]=directional_data41(x(1:19),P,H,pl);mem=h-max(0,-v).^2./(2*ac);if j==1,m0=min(mem);end;minB=min(minB,min(mem));
   if min(mem)<-1e-9,status='OUTSIDE_B';if done>0,bad=true;end;break;end
   lo=[0;-1;-1;-1];hi=[20;1;1;1];T=mg;Td=0;nom=sc{k,3};
   if dyn,T=x(20);Td=x(21);K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);if ~K.ok,status='THRUST_KERNEL_REJECT';break;end;lo(1)=K.nu(1);hi(1)=K.nu(2);b0=b0+A0(:,1)*T;A0(:,1)=0;nom=[2*(nom(1)-T-H*Td)/H^2;nom(2:4)];end
   S=max(1,max(abs(lo),abs(hi)));tm=tic;[A,b,~,L]=build42(x(1:19),P,H,pl,h,v,A0,b0,ac,lo,hi,dyn,T,Td,true);[u,info]=repair43(A,b,lo,hi,nom,S,qp,lp);ms=1000*toc(tm);maxms=max(maxms,ms);
   if isempty(u),status='NO_CERTIFIED_ROW_INPUT';audit(end+1,:)={sc{k,1},dyn,j,min(mem),false,info.lp,info.rawResidual,NaN,NaN,ms,NaN,info.status};break;end %#ok<AGROW>
   if dyn&&~CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1)),status='KERNEL_CANDIDATE_REJECT';break;end
   [ok,ex,phys,endB]=hold_audit42(x(1:19),P,H,pl,u,dyn,T,Td,h,v,A0,b0,L,ac);bad=bad||~ok;minPhys=min(minPhys,phys);
   [~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));x=Y(end,:)';done=done+1;accepted=accepted+1;
   audit(end+1,:)={sc{k,1},dyn,j,min(mem),true,info.lp,info.rawResidual,phys,endB,ms,ex,info.status}; %#ok<AGROW>
  end
  rows(end+1,:)={sc{k,1},dyn,H,m0,done,status,minB,minPhys,maxms,done==12}; %#ok<AGROW>
 end
end
r=struct('passed',~bad&&accepted>0,'scope','Repeated exact-model one-hold sufficient-row audit on same fixed planes, actual state and D2T thrust chain carried. Next-cycle row infeasibility is distinct from physical impossibility. Finite ODE replay is not a proof of recursive feasibility.','cases',cell2table(rows,'VariableNames',{'Case','Dynamic','H','InitialB','CompletedHolds','Status','MinB','MinPhysical','MaxBuildSelectMs','All12'}),'audit',cell2table(audit,'VariableNames',{'Case','Dynamic','Step','StartB','OneHold','LP','RawResidual','ODEPhysical','ODEEndB','Ms','LowerExcess','Source'}));
end

function r=funnel_expansion43(P,H)
% Galilean symmetry: exact p->p+a+w*t, v->v+w, other states and inputs
% unchanged. Fixed environment: all path geometry gaps lose <=|a|+Tf|w|;
% terminal translated core uses fixed terminal planes with n'*w>=0.
% Proves a larger union, not a larger arbitrary transverse ellipsoid.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=24;none=struct([]);p0=[0;0;4];
c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);cc=improved_local_set(P,H,p0);D=directions42();rows=cell(0,15);audit=cell(0,8);bad=false;admitted=0;
for j=1:2
 d=D(:,j);sp=[.2 .5];sp=sp(j);[x,U,tf,gap,ok]=flat_proposal42(d,sp,P,H,G);
 if ~ok,rows(end+1,:)={j,sp,tf,false,'NO_CT_WITNESS',NaN,NaN,NaN,NaN,NaN,NaN,0,NaN,NaN,NaN};continue;end
 [parts,~]=flat_env42(x,d,gap,P,G);N=size(U,2);tf=N*H;[Z,F]=plan_linear_map18(cc,N);Fi=pinv(F);S=[20;1;1;1];lo=[0;-1;-1;-1];hi=[20;1;1;1];tm=tic;
 for it=1:12
  [xf,numOK]=flow_plan18(x,U,P,H);if ~numOK,break;end
  [nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);if nt&&ratio<.1,break;end
  delta=Fi*(-Z*chart(xf,x(8:10)));U=min(hi,max(lo,U+S.*reshape(delta,4,N)));
 end
 [xf,numOK]=flow_plan18(x,U,P,H);nt=false;if numOK,[nt,~]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);end
 valid=false;status='TERMINAL_REJECT';a=[];
 if nt
  cache=feedback_nominal36(x,U,P,H,parts,o);status='NOMINAL_REJECT';
  if cache.valid
   for dd=[.0001 .0005 .001]
    [a,status]=feedback_compile35(x,U,P,H,parts,o,c,b,dd,5*dd,cache);if a.valid,valid=true;break;end
   end
  end
 end
 compilems=1000*toc(tm);
 if ~valid,rows(end+1,:)={j,sp,tf,false,status,NaN,NaN,NaN,NaN,NaN,NaN,0,NaN,NaN,compilems};continue;end
 [pl,g,yes]=ray_planes32(a.pr,zeros(3,1),P,G,parts,o);tg=g-b.dx(3)-P.cableL*b.dx(5);margin=min(a.phys,tg)-o.margin;ray=-d;rate=min([pl.n]'*ray);
 % Choose a fixed position offset and safe-direction velocity shift; path
 % bound includes both, terminal translated moving core is safe forever.
 posrad=.25*margin;velrad=.5*margin/tf;shift=posrad*d;w=velrad*ray;allowed=yes&&margin>0&&rate>=0&&norm(shift)+tf*norm(w)<margin;
 Ci=a.C(:,:,1)\eye(19);oldP=a.r(1)*norm(Ci(8:10,:),2);oldV=a.r(1)*norm(Ci(11:13,:),2);done=0;minPhys=inf;maxRatio=0;
 if allowed
  admitted=admitted+1;xx=x;xx(8:10)=xx(8:10)+shift;xx(11:13)=xx(11:13)+w;
  for l=1:N+8
   t0=(l-1)*H;y=xx;y(8:10)=y(8:10)-shift-t0*w;y(11:13)=y(11:13)-w;
   if l<=N,[u,~,ok,~]=feedback_select36(a,l,y,a.U(:,l));else,[zz,ck]=orbit_chart32(orbit_rot32(y,a.pr-c.x0(8:10),0),c);[u,up]=orbit_block_filter33(zz,c.u0,c,b);ok=ck&&norm(c.C*zz)<=b.R&&up<=b.R;end
   if ~ok,bad=true;break;end
   [~,Y]=ode45(@(~,z)CBF_COMMON_MODEL(z,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));
   gm=inf;for k=1:size(Y,1),z=Y(k,:)';pp=makeplanes(z,P,G,parts,o);gm=min(gm,min(gaps(z,zeros(6,1),u,P,G,pp,o)));end
   xx=Y(end,:)';y=xx;y(8:10)=y(8:10)-shift-l*H*w;y(11:13)=y(11:13)-w;
   if l<=N,ratio=norm(a.C(:,:,l+1)*(y-a.X(:,l+1)))/a.r(l+1);else,[zz,ck]=orbit_chart32(orbit_rot32(y,a.pr-c.x0(8:10),0),c);ratio=norm(c.C*zz)/b.R;bad=bad||~ck;end
   minPhys=min(minPhys,gm);maxRatio=max(maxRatio,ratio);bad=bad||gm<-1e-7||ratio>1+1e-6;done=done+1;audit(end+1,:)={j,sp,l,norm(shift+l*H*w),norm(w),ratio,gm,ok}; %#ok<AGROW>
  end
 end
 rows(end+1,:)={j,sp,tf,allowed,status,oldP,oldV,posrad,velrad,margin,rate,done,minPhys,maxRatio,compilems}; %#ok<AGROW>
end
r=struct('passed',~bad&&admitted>0,'scope','Exact position/velocity translation symmetry enlarges certified DT RAW braking funnel union in static environment. Offset chosen at entry and carried, no reset; terminal moving hover core requires every fixed terminal plane to have nonnegative drift. Full path and terminal geometric reserve checked, no speed cap or general 3D coverage; offline nominal funnel retained.','cases',cell2table(rows,'VariableNames',{'Direction','Speed','Duration','CertifiedTranslation','BaseStatus','BasePosOuterRadius','BaseVelOuterRadius','PositionOffset','VelocityOffset','TranslationBudget','MinTerminalPlaneRate','AuditSteps','MinPhysical','MaxRatio','CompileMs'}),'audit',cell2table(audit,'VariableNames',{'Direction','Speed','Step','PositionShift','VelocityShift','EndRatio','ODEPhysical','Candidate'}));
end

% ========================= REV044 =========================
% Common-policy certificates. No simplified plant propagation: all audit
% trajectories use CBF_COMMON_MODEL (and its exact D2T extension).
function c=modal_design44(P,H,dt,dyn,vertical,R,k)
c=struct('dt',dt,'dyn',dyn,'vertical',vertical,'H',H,'R',R,'M',P.m+P.mL,'I',P.m*P.cableL,'g',P.gravity,'J',P.J(:),'thetaL',50,'thetaB',30,'cy',20,'ky',.5);
if ~dyn,k=k(1);end;k=k(:)';c.k=k;
if dt
 r=exp(-k*H);
 if dyn,D=r.^2+4*r+1;a=3*(r-1).*(r+1)./(H*D);j=6*(r-1).^2./(H^2*D);w=(r-1).*j/H;S=[ones(size(k));a;j];d=(H+.5*H^2*a+H^3*j/6+H^4*w/24)./(1-r);
 else,a=(r-1)/H;j=0;w=0;S=1;d=H*(1+r)./(2*(1-r));end
else
 r=exp(-k*H);a=-k;j=k.^2;w=-k.^3;if dyn,S=[ones(size(k));a;j];else,S=1;j=0;w=0;end;d=1./k;
end
c.r=r;c.a=a;c.j=j;c.w=w;c.S=S;c.Si=S\eye(size(S));c.d=d;c.cc=cosd(c.thetaL);c.W=sqrt(2*c.M*c.g/c.I*(1-c.cc));c.CE=0;c.CP=0;c.L=0;c.beta=zeros(numel(k),1);c.by=0;c.rho=max(r);c.valid=true;
% Full 3-D D2T held nonlinear remainder, quadratic in modal norm + yaw.
if dt&&~vertical
 A=max(abs(a));B=max(abs(j));C=max(abs(w));g=c.g;J=c.J;Dj=max(J)-min(J);den=g-A*R;
 if den<=0,c.valid=false;return;end
 B1=B/den;O0=B1+1/c.cy;N=C+(g+A*R)*B1^2*R;
 B2=C/den+(2*B*B1/den+B1^2)*R;
 ta=max(J)*(B2+O0^2*R+c.ky/c.cy)+Dj*O0^2*R;
 O=(max(J)*O0+H*ta)/min(J);Od=(ta+Dj*O^2*R)/min(J);
 B3=(2*Dj/min(J)+3)*O*Od+O^3*R;Tbar=g+(A+H*B+.5*H^2*N)*R;
 L=3*N*O+3*(B+H*N)*(Od+O^2*R)+Tbar*B3;
 beta=abs(c.Si)*(L*[H^4/24;H^3/6;H^2/2]);by=.5*H^2*abs(J(1)-J(2))/J(3)*O*Od;
 rho=max([r,abs(1-c.ky*H)])+R*(sum(beta)+c.cy*by);
 c.L=L;c.beta=beta;c.by=by;c.rho=rho;c.tauBound=ta*R;c.nuBound=c.M*N*R;c.accBound=(A+L*H^3*R/6)*R;
 c.Tmin=c.M*(g-(A+H*B+.5*H^2*N)*R);c.Tmax=c.M*Tbar;
 c.valid=rho<1&&c.Tmin>0&&c.Tmax<=20&&c.tauBound<=1&&c.accBound<=g*sind(c.thetaB)&&P.mL/c.M*c.Tmin*cosd(c.thetaL+c.thetaB)>=.05;
 if c.valid
  c.CE=max(L*H^4/24,(sum(beta)+L*H^4/24)/(1-rho^2));
  c.CP=max(L*H^5/120,(d*beta+L*H^5/120)/(1-rho^2));
 end
end
end

function R=rot44(Q)
q=Q(2:4);a=Q(1);R=(a*a-q'*q)*eye(3)+2*q*q'+2*a*[0 -q(3) q(2);q(3) 0 -q(1);-q(2) q(1) 0];
end

function [z,p,v,a,j,y,om,b,bd,E,Wq]=modal_state44(x,c,P)
[~,d]=CBF_COMMON_MODEL(x(1:19),zeros(4,1),P);q=x(14:16);p=x(8:10)-c.I/c.M*q;v=x(11:13)-c.I/c.M*d.pTdot;om=x(5:7);R=rot44(x(1:4));b=R(:,3);bd=R*cross(om,[0;0;1]);y=om(3);a=zeros(3,1);j=a;
if c.dyn,a=x(20)/c.M*b-[0;0;c.g];j=(x(21)*b+x(20)*bd)/c.M;end
if c.vertical
 if c.dyn,z=c.Si*[v(3);a(3);j(3)];else,z=v(3);end
else,z=c.Si*[v';a';j'];end
Wq=norm(d.pTdot);E=-q(3)-c.I/(2*c.M*c.g)*Wq^2;
end

function env=modal_env44(P,G,gap)
% Fixed opposing halfspaces; all six full body/load/cable support envelopes.
% Planes represent a conservative cell, not arbitrary obstacle geometry.
n=[eye(3),-eye(3),[0;0;1]];p0=[0;0;4];off=zeros(size(n,2),1);ell=P.m*P.cableL/(P.m+P.mL);
for i=1:size(n,2),off(i)=min(directional_offset(n(:,i),P,G,50));end
b=n'*p0+off-gap;b(end)=0;env=struct('n',n,'off',off,'b',b,'p0',p0,'G',G);
end

function [mem,m]=modal_member44(x,c,P,env)
[z,p,v,a,j,y,om,b,bd,E,Wq]=modal_state44(x,c,P);s=sqrt(sum(z.^2,2));V=sum(s);if ~c.vertical,V=V+c.cy*abs(y);end
A=abs(c.a)*s;B=abs(c.j)*s;C=abs(c.w)*s;Tmin=c.M*(c.g-A);Tmax=c.M*(c.g+A);tauBound=0;
if ~c.vertical
 den=max(1e-12,c.g-A);B1=B/den;O=B1+abs(y);B2=C/den+2*B*B1/den+B1^2;
 tauBound=max(c.J)*(B2+O^2+c.ky*abs(y))+(max(c.J)-min(c.J))*O^2;
end
n=env.n;if c.vertical,proj=z*n(3,:);drift=n(1:2,:)'*v(1:2);else,proj=z*n;drift=zeros(size(n,2),1);end
D=(c.d*max(0,-proj))';h=n'*p+env.off-env.b;energy=E-c.cc-c.W/c.g*(sum(s)+c.CE*V^2);
mem=[energy;h-D-c.CP*V^2;Tmin;20-Tmax;1-tauBound;c.g*sind(c.thetaB)-A;P.mL/c.M*Tmin*cosd(c.thetaL+c.thetaB)-.05];
if c.dt&&~c.vertical
 % Uniform design bounds replace instantaneous CT torque/angle bounds.
 mem=[energy;h-D-c.CP*V^2;c.R-V;double(c.valid)-.5];
elseif c.vertical
 % Exact manifold: b=e3, omega_xy=0. yaw allowed, horizontal drift
 % nonnegative in every plane (opposite walls force zero normal drift).
 mem=[mem;drift];if norm(b-[0;0;1])>1e-9||norm(om(1:2))>1e-9,mem=[mem;-1];end
 if c.dyn&&c.dt,mem=[mem;c.R-sum(s)];end
else,mem=[mem;c.R-V];end
m=struct('z',z,'p',p,'v',v,'a',a,'j',j,'y',y,'om',om,'b',b,'bd',bd,'E',E,'Wq',Wq,'s',s,'V',V,'D',D,'h',h,'energy',energy,'drift',drift,'A',A,'B',B,'C',C,'tauBound',tauBound);
end

function x=modal_init44(P,c,env,z,ang,spin,yaw)
% Construct the actual original state with specified COM modes, arbitrary
% admissible cable angle and tangent swing, without replacing the plant.
if c.vertical,v=[0;0;sum(z)];a=[0;0;c.a*z];j=[0;0;c.j*z];else,v=sum(z,1)';a=(c.a*z)';j=(c.j*z)';end
if ~c.dyn,a=zeros(3,1);j=a;end
F=a+[0;0;c.g];b=F/norm(F);Q=[1+b(3);-b(2);b(1);0];Q=Q/norm(Q);Rot=rot44(Q);bd=(eye(3)-b*b')*j/norm(F);om=cross([0;0;1],Rot'*bd)+[0;0;yaw];
q=[sind(ang);0;-cosd(ang)];qd=spin*[cosd(ang);0;sind(ang)];x=[Q;om;env.p0+c.I/c.M*q;v+c.I/c.M*qd;q;cross(q,qd)];
if c.dyn,x=[x;c.M*norm(F);c.M*b'*j];end
end

function u=modal_input44(x,c,P)
[z,~,~,~,~,y,om,b,bd]=modal_state44(x,c,P);
if c.vertical
 if c.dyn,u=[c.M*c.w*z;0;0;0];else,u=[c.M*(c.g+c.a*z);0;0;0];end
else
 w=(c.w*z)';T=x(20);Td=x(21);nu=c.M*b'*w+T*dot(bd,bd);bdd=(c.M*w-nu*b-2*Td*bd)/T;
 R=rot44(x(1:4));g=R'*bdd-cross(om,cross(om,[0;0;1]));od=cross([0;0;1],g)+[0;0;-c.ky*y];tau=c.J.*od+cross(om,c.J.*om);u=[nu;tau];
end
end

function dx=modal_rhs44(t,x,c,P)
u=modal_input44(x,c,P);dx=actual43(t,x,u,P,c.dyn);
end

function [phys,ten,speed]=modal_phys44(x,u,c,P,env)
if c.dyn,T=x(20);else,T=u(1);end
[~,d]=CBF_COMMON_MODEL(x(1:19),[T;u(2:4)],P);q=x(14:16);ten=P.mL/c.M*(c.I*norm(d.pTdot)^2-T*q'*d.b3);n=env.n;G=env.G;
gaps=min([n'*d.pDrone-G.droneSafetyRadius,n'*d.pLoad-G.loadSafetyRadius,min(n'*d.pDrone,n'*d.pLoad)-G.cableSafetyRadius],[],2)-env.b;
phys=min([gaps;d.b3(3)-cosd(40);-q(3)-cosd(60);ten-.05;T;20-T;1-abs(u(2:4))]);speed=norm(x(11:13)-c.I/c.M*d.pTdot);
end

function [done,mp,mm,mv,mt,turn,ms,err,endSpeed]=modal_run44(x,c,P,env,N)
[~,m]=modal_member44(x,c,P,env);b0=m.b;done=0;mp=inf;mm=inf;mv=0;mt=inf;turn=0;ms=0;err=0;
for k=1:N
 t=tic;u=modal_input44(x,c,P);ms=max(ms,1000*toc(t));[~,m0]=modal_member44(x,c,P,env);
 if c.dt,f=@(t,y)actual43(t,y,u,P,c.dyn);else,f=@(t,y)modal_rhs44(t,y,c,P);end
 [~,Y]=ode45(f,linspace(0,c.H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
 for j=1:size(Y,1)
  y=Y(j,:)';if c.dt,uu=u;else,uu=modal_input44(y,c,P);end
  [pp,tt,ss]=modal_phys44(y,uu,c,P,env);mp=min(mp,pp);mt=min(mt,tt);mv=max(mv,ss);[me,m]=modal_member44(y,c,P,env);
  if ~c.dt||j==size(Y,1),mm=min(mm,min(me));end
  turn=max(turn,acos(max(-1,min(1,b0'*m.b))));
 end
 x=Y(end,:)';[~,m1]=modal_member44(x,c,P,env);target=c.r(:).*m0.z;ee=sqrt(sum((m1.z-target).^2,2));
 if c.dt&&~c.vertical,err=max([err;ee-c.beta*m0.V^2;abs(m1.y-(1-c.ky*c.H)*m0.y)-c.by*m0.V^2]);else,err=max([err;ee]);end
 done=done+1;
 if mp< -1e-7||mm< -1e-7||err>1e-7,break;end
end
turn=rad2deg(turn);[~,final]=modal_member44(x,c,P,env);endSpeed=norm(final.v);
end

function r=signed_joint_kernel44(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,17);bad=false;count=0;
for dt=[false true],for dyn=[false true]
 c=modal_design44(P,H,dt,dyn,true,2,[.8 1.6 3]);
 for gap=[.5 2],for sp=[-.5 .05 .5 1 1.5],for ang=[0 25]
  env=modal_env44(P,G,gap);if dyn,z=[sp;0;0];else,z=sp;end;x=modal_init44(P,c,env,z,ang,.1,.1);[mem,m]=modal_member44(x,c,P,env);member=min(mem)>=-1e-12;done=0;mp=NaN;mm=NaN;mv=NaN;mt=NaN;err=NaN;ms=NaN;endSpeed=NaN;
  if member,[done,mp,mm,mv,mt,~,ms,err,endSpeed]=modal_run44(x,c,P,env,ceil(.5/H));bad=bad||mp< -1e-7||mm< -1e-7||err>1e-7;count=count+1;end
  rows(end+1,:)={dt,dyn,H,gap,sp,ang,member,min(mem),m.energy,max(m.D),done,mp,mm,mv,mt,err,endSpeed}; %#ok<AGROW>
 end,end,end
end,end
r=struct('passed',~bad&&count>0,'scope','Exact vertical-thrust invariant manifold, original full cable ODE, opposing fixed planes and bounded vertical COM speed; signed modal tail, energy budget, CT/DT and RAW/D2T distinct exact input laws. No arbitrary body tilt. Fixed environment; numerical integration is audit.','cases',cell2table(rows,'VariableNames',{'Discrete','Dynamic','H','FixedGap','InitialCOMVz','CableAngle','Member','MinInitial','EnergyReserve','MaxDirectionalTail','Cycles','MinPhysical','MinMembership','MaxCOMSpeed','MinTension','ModalErrorExcess','EndCOMSpeed'}));
end

function c=full_design44(P,H,dt)
if ~dt,c=modal_design44(P,H,false,true,false,2,[.8 1.6 3]);return;end
% Fixed declared grid: select largest proven radius with reserve on rho.
% Offline design only; do not choose gains by trajectory success.
c=modal_design44(P,H,true,true,false,.001,[.2 .6 1.5]);
for R=[.002 .005 .01 .02 .03 .04 .05 .075 .1 .15 .2 .3 .5]
 q=modal_design44(P,H,true,true,false,R,[.2 .6 1.5]);if q.valid&&q.rho<=1-.2*(1-max(q.r)),c=q;end
end
end

function r=common_policy_barrier44(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,22);bad=false;cnt=zeros(1,2);aud=cell(0,14);
for dt=[false true]
 c=full_design44(P,H,dt);
 for gap=[.5 2],for dir=1:3,for ang=[0 25 40]
  env=modal_env44(P,G,gap);d=eye(3);d=d(:,dir)';
  if dt,amp=.7*c.R;else,amp=.5;end
  for kind=1:2
   if kind==1,z=[amp*d;zeros(2,3)];else,z=[.7*amp*d;-.2*amp*circshift(d,[0 1]);.1*amp*circshift(d,[0 2])];end
   yaw=0;if kind==2,if dt,yaw=.0001;else,yaw=.005;end,end
   x=modal_init44(P,c,env,z,ang,.1,yaw);[me,m]=modal_member44(x,c,P,env);member=c.valid&&min(me)>=-1e-12;done=0;mp=NaN;mm=NaN;mv=NaN;mt=NaN;turn=NaN;ms=NaN;err=NaN;endSpeed=NaN;duration=.5;if gap==2&&ang==0&&kind==1,duration=3;end
   if member,[done,mp,mm,mv,mt,turn,ms,err,endSpeed]=modal_run44(x,c,P,env,ceil(duration/H));bad=bad||mp< -1e-7||mm< -1e-7||err>1e-7;cnt(1+dt)=cnt(1+dt)+1;end
   rows(end+1,:)={dt,H,gap,dir,ang,kind,m.V,norm(m.v),member,min(me),m.energy,max(m.D)+c.CP*m.V^2,done,mp,mm,mv,mt,turn,err,ms,endSpeed,duration}; %#ok<AGROW>
  end
 end,end,end
end
for mass=unique([.05,P.mL,.30]),PP=P;PP.mL=mass;for HH=unique([.01,H,.05]),sel=full_design44(PP,HH,true);
 for R=unique([.002 .005 .01 .02 .03 .05 .1 .2 .5 1 sel.R])
  q=modal_design44(PP,HH,true,true,false,R,[.2 .6 1.5]);aud(end+1,:)={HH,mass,R,q.valid,q.rho,q.L,q.CE,q.CP,q.tauBound,q.nuBound,q.accBound,max(q.beta),abs(R-sel.R)<1e-12,q.valid&&q.rho<=1-.2*(1-max(q.r))}; %#ok<AGROW>
 end
end,end
r=struct('passed',~bad&&all(cnt>0),'scope','Exact 3-D COM CT D2T feedback linearization and separate DT D2T actual polynomial-thrust/torque hold with quadratic modal remainder and yaw contraction. Common energy and signed geometry tail, opposing planes, finite COM speed and convergence. DT radius may be conservative; not general viability kernel or arbitrary nominal input.','cases',cell2table(rows,'VariableNames',{'Discrete','H','FixedGap','Direction','CableAngle','ModalMix','ModalV','COMSpeed','Member','MinInitial','EnergyReserve','MaxDirectionalTail','Cycles','MinPhysical','MinMembership','MaxCOMSpeed','MinTension','AxisTurnDeg','ModalErrorExcess','MaxPolicyMs','EndCOMSpeed','RequestedDuration'}),'audit',cell2table(aud,'VariableNames',{'H','LoadMass','Radius','DesignValid','Rho','SnapDerivativeCoeff','EnergyQuadraticCoeff','PositionQuadraticCoeff','TorqueBound','NuBound','AccelBound','MaxModeErrorCoeff','SelectedRadius','ContractionReserve'}));
end

function r=fixed_environment_sweep44(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,15);
for dt=[false true],c=full_design44(P,H,dt);
 for gap=[.25 .5 1 2],env=modal_env44(P,G,gap);
  for dir=1:3,d=eye(3);d=d(:,dir)';for sp=[.005 .02 .05 .2 .5 1 1.5],for ang=[0 20 40]
   for kind=1:2
    if kind==1,z=[sp*d;zeros(2,3)];else,z=c.Si*[sp*d;zeros(2,3)];end
    x=modal_init44(P,c,env,z,ang,.1,0);[me,m]=modal_member44(x,c,P,env);member=c.valid&&min(me)>=-1e-12;
    rows(end+1,:)={dt,H,gap,dir,sp,ang,kind,member,min(me),m.energy,m.V,c.R,max(m.D)+c.CP*m.V^2,rad2deg(acos(max(-1,min(1,m.b(3))))),m.tauBound}; %#ok<AGROW>
   end
  end,end,end
 end
end
r=struct('passed',true,'scope','Fixed opposing planes, fixed ground, speed/cable sweep. Modal state 1 already braking; state 2 upright pure COM velocity. No change of obstacle gap with speed. Membership only, outside is not impossibility.','cases',cell2table(rows,'VariableNames',{'Discrete','H','FixedGap','Direction','Speed','CableAngle','InitialKind','Member','MinInitial','EnergyReserve','ModalV','DesignR','RequiredMaxTail','BodyTiltDeg','CTWitnessTorqueBound'}));
end

function [ok,res,aux]=modal_candidate44(x,u,c,P,env)
% General held D2T candidate. No future input simulation. All rows below
% use exact initial snap plus analytic Taylor remainder and Bernstein bounds.
% If accepted, the next sample is in the *proven* common-policy kernel.
assert(c.dt&&c.dyn&&~c.vertical,'CBF44:Candidate','Requires 3D DT D2T');
[~,m]=modal_member44(x,c,P,env);H=c.H;T=x(20);Td=x(21);nu=u(1);tau=u(2:4);J=c.J;Dj=max(J)-min(J);om=m.om;Rot=rot44(x(1:4));ez=[0;0;1];
od=(tau-cross(om,J.*om))./J;bdd=Rot*(cross(od,ez)+cross(om,cross(om,ez)));w=(nu*m.b+2*Td*m.bd+T*bdd)/c.M;
TB=[T,T+H*Td/2,T+H*Td+.5*H^2*nu];Tlo=min(TB);Thi=max(TB);TD=max(abs([Td,Td+H*nu]));
O=(norm(J.*om)+H*norm(tau))/min(J);Od=(norm(tau)+Dj*O^2)/min(J);Odd=2*Dj/min(J)*O*Od;
L=(3*abs(nu)*O+3*TD*(Od+O^2)+max(abs(TB))*(Odd+3*O*Od+O^3))/c.M;
% Snap derivative bound is valid along this held input (regardless of
% whether the initial state is in the kernel). Exact body momentum bound.
B=[m.a,m.a+.5*H*m.j,m.a+H*m.j+.5*H^2*w];Bn=sqrt(sum(B.^2,1));Ia=H*sum(Bn)/3+L*H^4/24;amax=max(Bn)+L*H^3/6;
v1=m.v+H*m.a+.5*H^2*m.j+H^3*w/6;a1=B(:,3);j1=m.j+H*w;Z=c.Si*[v1';a1';j1'];eb=abs(c.Si)*(L*[H^4/24;H^3/6;H^2/2]);
yerr=.5*H^2*abs(J(1)-J(2))/J(3)*O*Od;Sv=sum(sqrt(sum(Z.^2,2)))+sum(eb);V1=Sv+c.cy*(abs(m.y+H*od(3))+yerr);
D1=(c.d*max(0,-Z*env.n))'+c.d*eb;dp=H*m.v+.5*H^2*m.a+H^3*m.j/6+H^4*w/24;pe=L*H^5/120;
PB=[zeros(3,1),H*m.v/4,H*m.v/2+H^2*m.a/12,3*H*m.v/4+H^2*m.a/4+H^3*m.j/24,dp];
path=m.h+min(env.n'*PB,[],2)-pe;
energy=m.E-c.cc-c.W/c.g*(Ia+Sv+c.CE*V1^2);
terminal=m.h+env.n'*dp-pe-D1-c.CP*V1^2;
res=[double(c.valid)-.5;c.R-V1;energy;terminal;path;Tlo;20-Thi;1-abs(tau);c.g*sind(c.thetaB)-amax;P.mL/c.M*Tlo*cosd(c.thetaL+c.thetaB)-.05];
ok=min(res)>=0;aux=struct('L',L,'EndVUpper',V1,'EnergyLower',energy,'EndGeomLower',min(terminal),'PathGeomLower',min(path),'AccelUpper',amax,'EndModeError',eb,'PositionError',pe);
end

function r=discrete_predecessor44(P,H)
G=CBF_COMMON_GEOMETRY(P);c=full_design44(P,H,true);rows=cell(0,19);bad=false;count=0;outside=0;
for gap=[.25 .5 2],env=modal_env44(P,G,gap);
 for dir=1:3,d=eye(3);d=d(:,dir)';for sc=[.25 .7 1.01 1.05],for kind=1:2
  amp=sc*c.R;if kind==1,z=[amp*d;zeros(2,3)];else,z=[.6*amp*d;.3*amp*circshift(d,[0 1]);-.1*amp*circshift(d,[0 2])];end
  x=modal_init44(P,c,env,z,20,.1,0);[me,m]=modal_member44(x,c,P,env);member=c.valid&&min(me)>=-1e-12;uw=modal_input44(x,c,P);nom=uw+[.1;.005;-.005;.002];
  % Fixed candidate list for research, not a QP or an input-domain claim.
  % Analytic witness is always available for a member, even if this extra
  % candidate certificate rejects it numerically or conservatively.
  frac=NaN;u=[];ta=tic;[wok,wres]=modal_candidate44(x,uw,c,P,env);last=wres;
  for a=[1 .5 .25 .125 .0625 .015625 0]
   v=uw+a*(nom-uw);[ok,res,aux]=modal_candidate44(x,v,c,P,env);last=res;if ok,u=v;frac=a;break;end
  end
  selectMs=1000*toc(ta);cert=~isempty(u);mp=NaN;endMem=NaN;actualV=NaN;ex=NaN;endGeom=NaN;endEnergy=NaN;
  if cert
   count=count+1;outside=outside+~member;[~,Y]=ode45(@(t,y)actual43(t,y,u,P,true),linspace(0,H,11),x,odeset('RelTol',1e-11,'AbsTol',1e-13));mp=inf;
   for j=1:size(Y,1),[p,~,~]=modal_phys44(Y(j,:)',u,c,P,env);mp=min(mp,p);end
   [ee,em]=modal_member44(Y(end,:)',c,P,env);endMem=min(ee);actualV=em.V;ex=actualV-aux.EndVUpper;endGeom=aux.EndGeomLower;endEnergy=aux.EnergyLower;
   bad=bad||mp< -1e-7||endMem< -1e-7||ex>1e-7;
  end
  rows(end+1,:)={H,gap,dir,sc,kind,member,min(me),m.V,wok,min(wres),cert,frac,min(last),selectMs,mp,endMem,actualV,ex,min([endGeom,endEnergy])}; %#ok<AGROW>
 end,end,end
end
r=struct('passed',~bad&&count>0,'scope','Candidate-specific one-hold certificate into proven 3D DT D2T modal kernel, not into an unproven stopping set. Candidate may start outside; no state reset or future constant-input assumption. Finite candidate list is only a test; witness existence for members follows from independent analytic theorem. No optimality or full-box feasibility claim.','outsideCertified',outside,'cases',cell2table(rows,'VariableNames',{'H','FixedGap','Direction','RadiusFraction','Mix','InitialMember','InitialReserve','InitialV','WitnessGate','WitnessGateMin','Accepted','NominalFraction','GateMin','SelectMs','MinPhysical','EndMemberMargin','ActualEndV','EndVUpperExcess','CertifiedEndGeomEnergyMin'}));
end

function r=recursive_failure_audit44(P,H)
% Reproduce REV043 on unchanged fixed planes. On a failure, expose every
% scalar threshold before the impossible-row sentinel. Compare fixed input
% certificate, not physical impossibility. Same initial conditions.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;kernel_path24();qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);lp=optimoptions('linprog','Display','none');rows=cell(0,12);aud=cell(0,17);bad=false;accepted=0;
for k=1:size(sc,1),for dyn=[false true]
 x=sc{k,2};pl=com_planes40(x,P,G,sc{k,4},o);if dyn,x=[x;mg;0];end;done=0;status='COMPLETE';prev=[];cold=NaN;warm=0;failcount=0;single=0;lpval=NaN;first=NaN;
 for j=1:12
  [h,v,A0,b0,~,~,~,names,ac]=directional_data41(x(1:19),P,H,pl);mem=h-max(0,-v).^2./(2*ac);if j==1,first=min(mem);end
  if min(mem)<-1e-9,status='OUTSIDE_B';if done>0,bad=true;end;break;end
  lo=[0;-1;-1;-1];hi=[20;1;1;1];T=mg;Td=0;nom=sc{k,3};
  if dyn,T=x(20);Td=x(21);K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);if ~K.ok,status='THRUST_KERNEL_REJECT';break;end;lo(1)=K.nu(1);hi(1)=K.nu(2);b0=b0+A0(:,1)*T;A0(:,1)=0;nom=[2*(nom(1)-T-H*Td)/H^2;nom(2:4)];end
  S=max(1,max(abs(lo),abs(hi)));tm=tic;[A,b,~,L,req]=build42(x(1:19),P,H,pl,h,v,A0,b0,ac,lo,hi,dyn,T,Td,true);[u,info]=repair43(A,b,lo,hi,nom,S,qp,lp);ms=1000*toc(tm);if j==1,cold=ms;else,warm=max(warm,ms);end
  if isempty(u)
   status='NO_CERTIFIED_ROW_INPUT';lpval=info.lp;nom=min(hi,max(lo,nom));trial=[nom,(lo+hi)/2];if ~isempty(prev),trial=[trial,min(hi,max(lo,prev))];end
   if dyn,trial=[trial,min(hi,max(lo,[0;0;0;0]))];else,trial=[trial,[mg;0;0;0]];end
   best=-inf;bestU=trial(:,1);bestL=L;
   for ii=1:size(trial,2)
    uu=trial(:,ii);[AA,bb,~,LL]=build42(x(1:19),P,H,pl,h,v,A0,b0,ac,uu,uu,dyn,T,Td,true);rr=min(AA*uu+bb);if rr>best,best=rr;bestU=uu;bestL=LL;end
    if rr>=0&&(~dyn||CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],uu(1))),single=single+1;end
   end
   for ii=1:numel(h)
    az=A0(ii,:);zu=b0(ii)+sum(max(az.*lo',az.*hi'));zl=b0(ii)+sum(min(az.*lo',az.*hi'));ell=L(ii);K0=h(ii)+H*v(ii)/2+ell*H^3/12;
    if K0>=0,Vstar=-4*ac(ii)*K0/(sqrt((ac(ii)*H)^2+8*ac(ii)*K0)+ac(ii)*H);else,Vstar=-2*K0/H;end
    zr=(Vstar-v(ii)+ell*H^2/2)/H;Fmax=h(ii)+H*v(ii)+.5*H^2*zu-ell*H^3/6-max(0,-v(ii)-H*zu+ell*H^2/2)^2/(2*ac(ii));
    if isinf(req(ii)),failcount=failcount+1;end
    Z=az*bestU+b0(ii);LB=bestL(ii);Fbest=h(ii)+H*v(ii)+.5*H^2*Z-LB*H^3/6-max(0,-v(ii)-H*Z+LB*H^2/2)^2/(2*ac(ii));
    aud(end+1,:)={sc{k,1},dyn,j,names{ii},ii,h(ii),v(ii),mem(ii),ell,zl,zu,zr,req(ii),Fmax,LB,Fbest,isinf(req(ii))}; %#ok<AGROW>
   end
   % Additional input-dependent tension rows logged separately (no fabricated acceleration).
   for ii=numel(h)+1:size(A,1)
    zmax=b(ii)+sum(max(A(ii,:).*lo',A(ii,:).*hi'));zmin=b(ii)+sum(min(A(ii,:).*lo',A(ii,:).*hi'));
    aud(end+1,:)={sc{k,1},dyn,j,'TENSION_ROW',ii,NaN,NaN,NaN,NaN,zmin,zmax,NaN,NaN,zmax,NaN,NaN,zmax<0}; %#ok<AGROW>
   end
   break;
  end
  if dyn&&~CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],u(1)),status='KERNEL_CANDIDATE_REJECT';break;end
  [ok,~,~,~]=hold_audit42(x(1:19),P,H,pl,u,dyn,T,Td,h,v,A0,b0,L,ac);bad=bad||~ok;[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));x=Y(end,:)';prev=u;done=done+1;accepted=accepted+1;
 end
 rows(end+1,:)={sc{k,1},dyn,H,first,done,status,lpval,failcount,single,cold,warm,done==12}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&accepted>0,'scope','Replay REV043 with named physical rows, untruncated terminal threshold and full-box maximum acceleration, sentinel count and singleton-input tighter certificate. Failure of sufficient rows is not a physical impossibility certificate. No continuation with uncertified input.','cases',cell2table(rows,'VariableNames',{'Case','Dynamic','H','InitialB','Completed','Status','LP','ImpossibleSentinels','SingletonCertificates','FirstMs','MaxLaterMs','All12'}),'audit',cell2table(aud,'VariableNames',{'Case','Dynamic','Step','RowName','RowIndex','h','hdot','B','FullBoxJerk','MinAccel','MaxAccel','TerminalRequiredAccel','CompactRequiredAccel','MaxTerminalLower','BestSingletonJerk','BestSingletonTerminalLower','ImpossibleRow'}));
end

function r=stopping_bound_refine44(P,H)
% Same initial state and fixed load support direction: universal necessary
% load-plane clearance lower bound vs exact CT modal common-policy upper.
% Upper uses full body/cable cone support; convert to initial load gap.
G=CBF_COMMON_GEOMETRY(P);c=full_design44(P,H,false);env=modal_env44(P,G,10);D=directions42();rows=cell(0,12);bad=false;cert=0;
for j=1:size(D,2),d=D(:,j);n=-d;
 for sp=[.05 .2 .5 1 1.5],for kind=1:2
  if kind==1,z=[sp*d';zeros(2,3)];else,z=c.Si*[sp*d';zeros(2,3)];end
  x=modal_init44(P,c,env,z,0,0,0);[me,m]=modal_member44(x,c,P,env);ok=min(me)>=0;low=0;
  for t=unique([H .05 .1 .15 .2 .3 .4 .5]),[a,~]=necessary43(x(1:19),n,P,t,0,20,16);low=max(low,a);end
  tail=c.d*max(0,-z*n);off=min(directional_offset(n,P,G,c.thetaL));actualLoad=n'*(x(8:10)-m.p)-G.loadSafetyRadius;up=tail+actualLoad-off;
  if ok,bad=bad||up<low-1e-7;cert=cert+1;else,up=NaN;end
  rows(end+1,:)={j,sp,kind,H,ok,low,up,tail,actualLoad-off,m.energy,m.V,rad2deg(acos(max(-1,min(1,m.b(3)))))}; %#ok<AGROW>
 end,end
end
r=struct('passed',~bad&&cert>0,'scope','Same-state all-input necessary load-plane bound versus sufficient CT D2T common-policy full-geometry plane gap. Pure velocity and already braking states separated. Upper uses worst cable cone support. No optimality or arbitrary obstacle contact claim.','cases',cell2table(rows,'VariableNames',{'Direction','COMSpeed','InitialKind','H','CommonPolicyMember','NecessaryLoadGap','SufficientLoadGap','COMTail','GeometryOverhead','EnergyReserve','ModalV','TiltDeg'}));
end

function r=runtime_audit44(P,H)
G=CBF_COMMON_GEOMETRY(P);c=full_design44(P,H,true);env=modal_env44(P,G,2);rows=cell(0,8);bad=false;
for j=1:300
 z=[.4*c.R*[cos(.1*j),sin(.1*j),.1];zeros(2,3)];x=modal_init44(P,c,env,z,20,.1,0);
 t=tic;[me,~]=modal_member44(x,c,P,env);mms=1000*toc(t);t=tic;u=modal_input44(x,c,P);pms=1000*toc(t);t=tic;[ok,res]=modal_candidate44(x,u,c,P,env);gms=1000*toc(t);
 bad=bad||min(me)<-1e-9;rows(end+1,:)={j,H,mms,pms,gms,mms+pms+gms,ok,min(res)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Arithmetic member/witness/candidate certificate timings separately, 300 deterministic states. First entry and later entries retained; not process cold start, not QP or full controller timing, not WCET. QP+LP timings in recursive_failure_audit.','cases',cell2table(rows,'VariableNames',{'Run','H','MemberMs','PolicyMs','CandidateMs','TotalMs','GateAccepted','MinGate'}));
end

function [Zdot,ydot]=modal_derivative44(x,u,c,P,m)
J=c.J;om=m.om;R=rot44(x(1:4));ez=[0;0;1];T=x(20);Td=x(21);
od=(u(2:4)-cross(om,J.*om))./J;bdd=R*(cross(od,ez)+cross(om,cross(om,ez)));w=(u(1)*m.b+2*Td*m.bd+T*bdd)/c.M;
Zdot=c.Si*[m.a';m.j';w'];ydot=od(3);
end

function [A,b,E,e]=ct_rows44(x,c,P,env,m)
% Exact directional derivatives of norm and negative part, including kinks.
% A*u+b>=0, E*u+e=0. Witness exists at every member in real arithmetic.
assert(~c.dt&&c.dyn&&~c.vertical,'CBF44:CTrows','Requires 3D CT D2T');
[Z0,y0]=modal_derivative44(x,zeros(4,1),c,P,m);Zc=zeros(3,3,4);yc=zeros(1,4);
for k=1:4,u=zeros(4,1);u(k)=1;[z,y]=modal_derivative44(x,u,c,P,m);Zc(:,:,k)=z-Z0;yc(k)=y-y0;end
A=zeros(0,4);b=zeros(0,1);E=zeros(0,4);e=zeros(0,1);dr=zeros(3,4);d0=zeros(3,1);
for i=1:3
 if m.s(i)==0
  E=[E;reshape(Zc(i,:,:),3,4)];e=[e;Z0(i,:)']; %#ok<AGROW>
 else
  unit=m.z(i,:)'/m.s(i);dr(i,:)=unit'*reshape(Zc(i,:,:),3,4);d0(i)=m.z(i,:)*Z0(i,:)'/m.s(i);
  A=[A;-dr(i,:)];b=[b;-d0(i)]; %#ok<AGROW>
 end
end
if m.y==0,E=[E;yc];e=[e;y0];else,A=[A;-sign(m.y)*yc];b=[b;-sign(m.y)*y0];end
[~,dd]=CBF_COMMON_MODEL(x(1:19),zeros(4,1),P);Edot=m.a'*dd.pTdot/c.g;
A=[A;-c.W/c.g*sum(dr,1)];b=[b;Edot-c.W/c.g*sum(d0)+4*m.energy];
for j=1:size(env.n,2)
 n=env.n(:,j);p=m.z*n;active=find(p<0);kink=find(p==0);zc=zeros(3,4);z0=Z0*n;
 for k=1:4,zc(:,k)=Zc(:,:,k)*n;end
 % max over all choices at p_i=0 is the exact upper directional
 % derivative of the negative-part sum. At most 2^3 combinations.
 for k=0:2^numel(kink)-1
  idx=active;for l=1:numel(kink),if bitget(k,l),idx=[idx;kink(l)];end,end %#ok<AGROW>
  if isempty(idx),aa=zeros(1,4);bb=0;else,aa=c.d(idx)*zc(idx,:);bb=c.d(idx)*z0(idx);end
  A=[A;aa];b=[b;n'*m.v+bb+4*(m.h(j)-m.D(j))]; %#ok<AGROW>
 end
end
end

function r=ct_shared_rows44(P,H)
% Joint QP for CT D2T. Exact zero modes use linear equalities (eliminate
% with a nullspace around the known witness). No continuity/WCET proof.
G=CBF_COMMON_GEOMETRY(P);c=full_design44(P,H,false);qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,20);bad=false;cnt=0;success=0;
lo=[-1000;-1;-1;-1];hi=-lo;S=[100;1;1;1];
for gap=[.5 2],env=modal_env44(P,G,gap);
 for dir=1:3,d=eye(3);d=d(:,dir)';for sp=[.05 .2 .5],for ang=[0 30],for mix=1:2
  if mix==1,z=[sp*d;zeros(2,3)];else,z=[.65*sp*d;-.25*sp*circshift(d,[0 1]);.1*sp*circshift(d,[0 2])];end
  x=modal_init44(P,c,env,z,ang,.1,.002);[me,m]=modal_member44(x,c,P,env);mem=min(me)>=-1e-12;Nrows=0;Neq=0;wres=NaN;weq=NaN;flag=NaN;qres=NaN;qeq=NaN;qcost=NaN;wcost=NaN;ms=NaN;nomOK=false;qok=false;
  if mem
   cnt=cnt+1;tm=tic;uw=modal_input44(x,c,P);[A,b,E,e]=ct_rows44(x,c,P,env,m);Nrows=size(A,1);Neq=size(E,1);wres=min([A*uw+b;uw-lo;hi-uw]);weq=max([0;abs(E*uw+e)]);
   nom=min(hi,max(lo,uw+[15;.1;-.15;.2]));nomOK=min([A*nom+b;nom-lo;hi-nom])>=0&&max([0;abs(E*nom+e)])<=1e-12;
   if isempty(E),N=eye(4);else,N=null(E.*S');end;Map=S.*N;AA=[A*Map;Map;-Map];bb=[A*uw+b;uw-lo;hi-uw];
   if size(N,2)==0,uq=uw;flag=1;else
    [zz,~,flag]=quadprog(2*eye(size(N,2)),2*N'*((uw-nom)./S),-AA,bb,[],[],[],[],[],qp);
    if isempty(zz),uq=nan(4,1);else,uq=uw+Map*zz;end
   end
   ms=1000*toc(tm);qres=min([A*uq+b;uq-lo;hi-uq]);qeq=max([0;abs(E*uq+e)]);qok=flag>0&&all(isfinite(uq))&&qres>=-1e-8&&qeq<=1e-8;qcost=norm((uq-nom)./S)^2;wcost=norm((uw-nom)./S)^2;
   bad=bad||wres< -1e-8||weq>1e-8;success=success+qok;
  end
  rows(end+1,:)={H,gap,dir,sp,ang,mix,mem,min(me),Nrows,Neq,wres,weq,nomOK,flag,qok,qres,qeq,wcost,qcost,ms}; %#ok<AGROW>
 end,end,end,end
end
r=struct('passed',~bad&&cnt>0,'scope','Exact CT D2T directional derivative rows for common modal invariant set. Norm zero handled by equality; negative-part kinks by all active subsets. Witness analytically feasible, QP only a numerical point test. Hard input box and norm-budget rows; no regularity or ZOH claim. Nu range research-only, not motor rate guarantee.','members',cnt,'qpSuccess',success,'cases',cell2table(rows,'VariableNames',{'H','FixedGap','Direction','Speed','CableAngle','Mix','Member','MinInitial','Rows','Equalities','WitnessResidual','WitnessEqualityError','NominalAdmissible','QPFlag','QPAccepted','QPResidual','QPEqualityError','WitnessCost','QPCost','BuildAndQPms'}));
end


% ========================= REV045 =========================
function env=env45(P,G,gap)
% Fixed box of separating planes, placed once around vertical physical parts.
n=[eye(3),-eye(3),[0;0;1]];pL=[0;0;4];pQ=pL+[0;0;P.cableL];
b=min([n'*pL-G.loadSafetyRadius,n'*pQ-G.droneSafetyRadius,min(n'*pL,n'*pQ)-G.cableSafetyRadius],[],2)-gap;b(end)=0;
off=zeros(size(b));for j=1:numel(b),off(j)=min(directional_offset(n(:,j),P,G,50));end
env=struct('n',n,'b',b,'off',off,'p0',pL+[0;0;P.m*P.cableL/(P.m+P.mL)],'G',G);
end

function [m,base,meta]=adaptive45(x,c,P,env)
% REV044 witness, tighter *state-dependent* whole-future cable cone.
% Floor ebar is nondecreasing under the same witness. Thus nested cone
% supports are nondecreasing; separate body/load/capsule rows are valid.
[base,z]=modal_member44(x,c,P,env);floorE=z.E-c.W/c.g*(sum(z.s)+c.CE*z.V^2);
th=acosd(min(1,max(c.cc,floorE)));N=size(env.n,2);off=zeros(N,3);G=env.G;ell=P.m*P.cableL/(P.m+P.mL);
for j=1:N
 n=env.n(:,j);a=offset_min(n,ell-P.cableL,th);b=offset_min(n,ell,th);
 off(j,:)=[a-G.droneSafetyRadius,min(a,b)-G.cableSafetyRadius,b-G.loadSafetyRadius];
end
part=env.n'*z.p-env.b-z.D-c.CP*z.V^2+off;
m=[base(1);part(:);base(N+2:end)];meta=struct('floorE',floorE,'angle',th,'part',part,'base',z,'adaptiveMin',min(part,[],1));
end

function r=adaptive_geometry45(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,22);bad=false;cnt=0;
for dt=[false true],for dyn=[false true],for vertical=[false true]
 if ~vertical&&~dyn,continue;end
 if vertical,c=modal_design44(P,H,dt,dyn,true,2,[.8 1.6 3]);else,c=full_design44(P,H,dt);end
 for gap=[.15 .5 1 2],env=env45(P,G,gap);
  for speed=[.05 .2 .5 1 1.5],for ang=[0 15 35],for signv=[-1 1]
   if vertical,if dyn,z=[signv*speed;0;0];else,z=signv*speed;end
   else,z=[signv*speed 0 0;zeros(2,3)];end
   x=modal_init44(P,c,env,z,ang,.05,0);[a,b,m]=adaptive45(x,c,P,env);im=c.valid&&min(a)>=-1e-10;old=c.valid&&min(b)>=-1e-10;
   bad=bad||min(a)<min(b)-1e-9;done=0;minm=NaN;minp=NaN;floorDrop=NaN;vm=NaN;vl=NaN;vq=NaN;
   if im
    cnt=cnt+1;minm=inf;minp=inf;floorDrop=0;vm=0;vl=0;vq=0;last=m.floorE;
    for k=1:ceil(.25/H)
     u=modal_input44(x,c,P);if dt,f=@(t,y)actual43(t,y,u,P,dyn);else,f=@(t,y)modal_rhs44(t,y,c,P);end
     [~,Y]=ode45(f,linspace(0,H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
     for l=1:size(Y,1)
      y=Y(l,:)';if dt,uu=u;else,uu=modal_input44(y,c,P);end
      [ph,~,sp]=modal_phys44(y,uu,c,P,env);minp=min(minp,ph);vm=max(vm,sp);
      qd=cross(y(17:19),y(14:16));vl=max(vl,norm(y(11:13)));vq=max(vq,norm(y(11:13)-P.cableL*qd));
      if ~dt||l==size(Y,1),[a1,~,mm]=adaptive45(y,c,P,env);minm=min(minm,min(a1));floorDrop=max(floorDrop,last-mm.floorE);last=mm.floorE;end
     end
     x=Y(end,:)';done=done+1;
    end
    bad=bad||minm<-1e-7||minp<-1e-7||floorDrop>1e-7;
   end
   rows(end+1,:)={dt,dyn,vertical,H,gap,signv*speed,ang,old,im,min(b),min(a),m.angle,m.adaptiveMin(1),m.adaptiveMin(2),m.adaptiveMin(3),done,minm,minp,floorDrop,vm,vl,vq}; %#ok<AGROW>
  end,end,end
 end
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','REV044 common policy retained, replace fixed 50deg support by nested state-dependent certified future cable cone. Separate part supports, fixed physical planes, exact-model CT/DT theorem conditional on REV044 hypotheses; DT D2T radius inherited. No arbitrary 3D RAW.','cases',cell2table(rows,'VariableNames',{'DT','D2T','Vertical','H','FixedGap','SignedSpeed','CableAngle','FixedConeMember','AdaptiveMember','FixedMin','AdaptiveMin','FutureCableDeg','BodyReserve','CableReserve','LoadReserve','Cycles','MinMembership','MinPhysical','EnergyFloorDrop','MaxCOMSpeed','MaxLoadSpeed','MaxBodySpeed'}));
end

function [a,ok]=flat_jet45(Z,k,P,box)
% Load output derivatives through sixth, ordinary Taylor coefficients of
% acceleration. Five decaying velocity modes; no COM dynamics imposed.
A=cell(3,1);for j=1:3
 A{j}=zeros(5,2);for l=1:5
  w=((-k(:)).^l).*Z(:,j)/factorial(l-1);
  if box,A{j}(l,:)=[sum(min(0,w)),sum(max(0,w))];else,A{j}(l,:)=sum(w)*[1 1];end
 end
end
A{3}(1,:)=A{3}(1,:)+P.gravity;ok=false;a=[];
try
 [q,eta]=normal_interval41(A,5);F=cell(3,1);
 for j=1:3,q{j}=-q{j}(:,[2 1]);term=q{j}(3:5,:).*[2;6;12];F{j}=(P.m+P.mL)*A{j}(1:3,:)-P.m*P.cableL*term(:,[2 1]);end
 [b,T]=normal_interval41(F,3);hd={i18const(1,3);i18const(0,3);i18const(0,3)};
 [b2,~]=normal_interval41(i18cross(b,hd,3),3);b1=i18cross(b2,b,3);C={b1,b2,b};om=cell(3,1);Jom=cell(3,1);
 for j=1:3
  jj=mod(j,3)+1;ll=mod(j+1,3)+1;col=C{jj};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end
  om{j}=i18dot(C{ll},dc,2);Jom{j}=P.J(j)*om{j};
 end
 gy=i18cross(om,Jom,1);tau=zeros(3,2);for j=1:3,tau(j,:)=P.J(j)*om{j}(2,:)+gy{j}(1,:);end
 a=struct('q',{q},'eta',eta,'T',T,'b',{b},'cols',{C},'omega',{om},'tau',tau);ok=true;
catch ME
 if ~any(strcmp(ME.identifier,{'CBFMethod:IntervalSqrt','CBFMethod:IntervalDenominator'})),rethrow(ME);end
end
end

function [me,phys,part]=flat_member45(p,Z,k,P,env)
% Nested interval box of every future modal component. No horizon cutoff.
[a,ok]=flat_jet45(Z,k,P,true);part=nan(size(env.n,2),3);phys=-inf;me=-inf;
if ~ok,return;end
G=env.G;for j=1:size(env.n,2)
 n=env.n(:,j);l=n'*p+sum(min(0,Z*n)./k(:))-env.b(j);qproj=i18proj(a.q,n,1);body=l-P.cableL*qproj(2);
 part(j,:)=[body-G.droneSafetyRadius,min(body,l)-G.cableSafetyRadius,l-G.loadSafetyRadius];
end
phys=[a.b{3}(1,1)-cosd(40);-a.q{3}(1,2)-cosd(60);P.mL*a.eta(1,1)-.05;a.T(1,1);20-a.T(1,2);1-max(abs(a.tau),[],'all');1000-2*max(abs(a.T(3,:)))];me=min([phys;part(:)]);
end

function [x,u,ud]=flat_state45(p,Z,k,P)
[a,ok]=flat_jet45(Z,k,P,false);assert(ok,'CBF45:FlatPoint','Invalid flat point');R=zeros(3);om=zeros(3,1);q=zeros(3,1);qd=q;
for j=1:3,col=a.cols{j};for l=1:3,R(l,j)=mean(col{l}(1,:));end;om(j)=mean(a.omega{j}(1,:));q(j)=mean(a.q{j}(1,:));qd(j)=mean(a.q{j}(2,:));end
s=.5*sqrt(1+trace(R));Q=[s;(R(3,2)-R(2,3))/(4*s);(R(1,3)-R(3,1))/(4*s);(R(2,1)-R(1,2))/(4*s)];
x=[Q;om;p;sum(Z,1)';q;cross(q,qd);mean(a.T(1,:));mean(a.T(2,:))];u=[x(20);mean(a.tau,2)];ud=[2*mean(a.T(3,:));u(2:4)];
end

function [p,Z]=flat_flow45(p0,Z0,k,t)
Z=exp(-k(:)*t).*Z0;p=p0+Z0'*((1-exp(-k(:)*t))./k(:));
end

function r=direct_flat_kernel45(P,H)
% Conditional CT invariant lift, exact projection to original plant. Not
% claim of arbitrary-state inverse or static physical-state QP. Same fixed
% scene for all speeds, independently varied modes and initial hover jets.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,22);bad=false;cnt=0;D=directions42();p=[0;0;4];
for gap=[.5 1 2],env=env45(P,G,gap);for gain=[.35 .6],k=gain*[1 1.7 2.6 3.7 5];S=bsxfun(@power,-k(:)',(0:4)');
 for d=1:size(D,2),for speed=[.05 .2 .5 1 1.5],for mix=1:2
  if mix==1,Z=[speed*D(:,d)';zeros(4,3)];else,Z=(S\[speed*D(:,d)';zeros(4,3)]);end
  tm=tic;[me,ph,part]=flat_member45(p,Z,k,P,env);ms=1000*toc(tm);member=me>=0;mp=NaN;mi=NaN;err=NaN;odeerr=NaN;maxTilt=NaN;maxLoad=NaN;maxBody=NaN;comCT=false;comDT=false;
  [aa,valid]=flat_jet45(Z,k,P,false); %#ok<ASGLU>
  if valid&&aa.b{3}(1,1)>0
   [x0,~,~]=flat_state45(p,Z,k,P);c=full_design44(P,H,false);b=modal_member44(x0,c,P,env);comCT=min(b)>=0;c=full_design44(P,H,true);b=modal_member44(x0,c,P,env);comDT=c.valid&&min(b)>=0;
  end
  if member
   cnt=cnt+1;mp=inf;mi=inf;err=0;maxTilt=0;maxLoad=0;maxBody=0;old=me;
   for t=linspace(0,max(2,8*H),9)
    [pt,zt]=flat_flow45(p,Z,k,t);[x,u,ud]=flat_state45(pt,zt,k,P);[m1,~,~]=flat_member45(pt,zt,k,P,env);mi=min(mi,m1);bad=bad||m1<old-1e-8;old=m1;
    [p1,z1]=flat_flow45(p,Z,k,t+1e-5);[p2,z2]=flat_flow45(p,Z,k,t-1e-5);x1=flat_state45(p1,z1,k,P);x2=flat_state45(p2,z2,k,P);err=max(err,norm((x1-x2)/(2e-5)-actual43(0,x,ud,P,true),inf));
    [~,dd]=CBF_COMMON_MODEL(x(1:19),u,P);n=env.n;gg=min([n'*dd.pDrone-G.droneSafetyRadius,n'*dd.pLoad-G.loadSafetyRadius,min(n'*dd.pDrone,n'*dd.pLoad)-G.cableSafetyRadius],[],2)-env.b;
    ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(dd.pTdot)^2-u(1)*dot(x(14:16),dd.b3));mp=min([mp;gg;dd.b3(3)-cosd(40);-x(16)-.5;ten-.05;u(1);20-u(1);1-abs(u(2:4));1000-abs(ud(1))]);
    maxTilt=max(maxTilt,acosd(max(-1,min(1,dd.b3(3)))));maxLoad=max(maxLoad,norm(x(11:13)));maxBody=max(maxBody,norm(x(11:13)-P.cableL*dd.pTdot));
   end
   [x0,~,~]=flat_state45(p,Z,k,P);[~,Y]=ode45(@(t,y)flat_rhs45(t,y,p,Z,k,P),[0 H],x0,odeset('RelTol',1e-11,'AbsTol',1e-13));[p1,z1]=flat_flow45(p,Z,k,H);x1=flat_state45(p1,z1,k,P);odeerr=norm(Y(end,:)'-x1,inf);
   bad=bad||mp<-1e-7||mi<-1e-7||err>1e-5||odeerr>1e-7;
  end
  rows(end+1,:)={H,gap,gain,d,speed,mix,member,me,min(ph),min(part(:,1)),min(part(:,2)),min(part(:,3)),comCT,comDT,mp,mi,err,odeerr,maxTilt,maxLoad,maxBody,ms}; %#ok<AGROW>
 end,end,end
end,end
r=struct('passed',~bad&&cnt>0,'scope','Direct load flat-output CT invariant lifted modal family. Nested signed component boxes certify entire infinite future, actual RAW input and D2T reconstructed with fixed heading; no COM stabilization. Projection is a controlled invariant family; not universal inverse, not physical-state memoryless QP, not a ZOH claim.','cases',cell2table(rows,'VariableNames',{'H','Gap','Gain','Direction','Speed','Mix','CertifiedCT','InitialMin','PhysicalBound','BodyReserve','CableReserve','LoadReserve','SameStateCOM_CT','SameStateCOM_DT','NumericPhysicalMin','NestedMin','DerivativeError','ODEError','MaxTilt','MaxLoadSpeed','MaxBodySpeed','OfflineBoundMs'}));
end

function dy=flat_rhs45(t,y,p,Z,k,P)
[pt,zt]=flat_flow45(p,Z,k,t);[~,~,ud]=flat_state45(pt,zt,k,P);dy=actual43(t,y,ud,P,true);
end

function [mem,A,b]=rows45(h,v,A0,b0,ac,method)
% All quantities h are signed plane distance or dimensionless angle margin.
% a has matching units h/s^2. Each is a different candidate, not a claimed
% general CBF. HOCBF is the standard relative-degree-two chain; D2T rank
% loss is kept, not bypassed by a fictitious virtual input.
lambda=4;
switch method
 case 1 % direct two-stage HOCBF
  B=v+lambda*h;mem=[h;B];A=A0;b=b0+lambda*v+lambda*B;
 case 2 % safe backstepping inspired: virtual velocity zero, tracking energy
  B=h-v.^2./(2*ac);mem=[h;B];A=(-v./ac).*A0;b=v-(v./ac).*b0+lambda*B;
 case 3 % signed stopping energy
  s=max(0,-v);B=h-s.^2./(2*ac);mem=[h;B];A=(s./ac).*A0;b=v+(s./ac).*b0+lambda*B;
 case 4 % smooth quadratic rectification of v+lambda*h
  s=max(0,-v-lambda*h);B=h-s.^2./(2*ac);mem=[h;B];A=(s./ac).*A0;b=v+(s./ac).*(b0+lambda*v)+lambda*B;
 otherwise,error('CBF45:Method','Unknown row method');
end
end

function [h,v,A,b,L]=cone_parts45(x,P,G,parts,H,lo,hi,dyn,T,Td)
% Cable covered by N+1 balls (rC+L/(2*N)); each point on capsule lies in
% at least one ball by triangle inequality. Geometry cover deliberately
% distinct from exact capsule fixed-plane support. All sphere obstacles.
M=P.m+P.mL;I=P.m*P.cableL;ell=I/M;q=x(14:16);qd=cross(x(17:19),q);Rot=rot44(x(1:4));b3=Rot(:,3);qa=-(eye(3)-q*q')*b3/I;qb=-norm(qd)^2*q;N=4;
cs=[-P.cableL,0,linspace(-P.cableL,0,N+1)];rad=[G.droneSafetyRadius,G.loadSafetyRadius,repmat(G.cableSafetyRadius+P.cableL/(2*N),1,N+1)];
h=zeros(4,0);v=zeros(3,0);A=zeros(3,4,0);b=zeros(3,0);L=zeros(0,1);
for j=1:numel(parts)
 assert(strcmp(parts(j).kind,'sphere'),'CBF45:ConeShape','Cone diagnostic expects spheres');
 for k=1:numel(cs)
  s=cs(k);p=x(8:10)+s*q;r=p-parts(j).center(:);vv=x(11:13)+s*qd;AA=[b3/M+(ell+s)*qa,zeros(3)];bb=-P.gravity*[0;0;1]+(ell+s)*qb;
  if dyn,bb=bb+AA(:,1)*T;AA(:,1)=0;end
  pp=struct('offset',ell+s);LL=jerk_box42(x,P,H,pp,lo,hi,dyn,T,Td,true);
  h(:,end+1)=[r;rad(k)+parts(j).params.radius];v(:,end+1)=vv;A(:,:,end+1)=AA;b(:,end+1)=bb;L(end+1,1)=LL(1); %#ok<AGROW>
 end
end
end

function [mem,A,b]=cone_rows45(r,v,A0,b0)
mem=[];A=[];b=[];
for j=1:size(r,2)
 p=r(1:3,j);s=r(4,j);vv=v(:,j);g=p'*p-s*s;w=norm(vv);
 if g<=0,mem=[mem;g;-inf];A=[A;zeros(1,4)];b=[b;-1];continue;end %#ok<AGROW>
 z=sqrt(g);B=p'*vv+w*z;mem=[mem;g;B]; %#ok<AGROW>
 if w==0
  % Dini derivative at zero velocity = p'a+sqrt(g)*||a||.
  % p'a>=0 is sufficient, not necessary. No division by zero.
  C=p';off=0;
 else,C=p'+z*vv'/w;off=w*w+w*(p'*vv)/z+4*B;end
 A=[A;C*A0(:,:,j)];b=[b;off+C*b0(:,j)]; %#ok<AGROW>
end
end

function [A,b]=hold_phys45(h,v,A0,b0,L,H)
% Cubic lower bound, Bernstein coefficients on 4 equal subintervals.
A=zeros(0,4);b=zeros(0,1);
for j=1:numel(h)
 for k=0:3
  s=k*H/4;t=(k+1)*H/4;
  for m=0:3
   p=[repmat(s,1,3-m),repmat(t,1,m)];Z=(p(1)*p(2)+p(1)*p(3)+p(2)*p(3))/6;
   C=h(j)+v(j)*sum(p)/3-L(j)*prod(p)/6;
   A(end+1,:)=Z*A0(j,:);b(end+1,1)=C+Z*b0(j); %#ok<AGROW>
  end
 end
end
end

function f=terminal_scalar45(h,v,a,method)
if method==1,f=v+4*h;elseif method==2,f=h-v.^2./(2*a);elseif method==3,f=h-max(0,-v).^2./(2*a);else,f=h-max(0,-v-4*h).^2./(2*a);end
end

function [A,b]=terminal_rows45(h,v,A0,b0,L,ac,H,lo,hi,method)
% Position and lower velocity are affine in z=hddot(0); for signed energy,
% direct HOCBF and rectified barrier, endpoint condition monotone in z.
% Symmetric backstepping energy uses two convex-square secants, one for
% each endpoint of the velocity interval. All are sufficient affine rows.
A=zeros(0,4);b=zeros(0,1);
for j=1:numel(h)
 aa=A0(j,:);bb=b0(j);zl=bb+sum(min(aa.*lo',aa.*hi'));zu=bb+sum(max(aa.*lo',aa.*hi'));
 p0=h(j)+H*v(j)-L(j)*H^3/6;v0=v(j)-L(j)*H^2/2;a=ac(j);
 if method==2
  for sig=[-1 1]
   vv=v(j)+sig*L(j)*H^2/2;vl=vv+H*zl;vh=vv+H*zu;
   sl=(vl+vh)/(2*a);it=-vl*vh/(2*a);
   A(end+1,:)=(H^2/2-sl*H)*aa;b(end+1,1)=p0-sl*vv-it+(H^2/2-sl*H)*bb; %#ok<AGROW>
  end
 else
  F=@(z)terminal_scalar45(p0+H^2*z/2,v0+H*z,a,method);
  if F(zu)<0,A(end+1,:)=zeros(1,4);b(end+1,1)=-1; %#ok<AGROW>
  elseif F(zl)<0
   ll=zl;rr=zu;for j2=1:45,mid=(ll+rr)/2;if F(mid)>=0,rr=mid;else,ll=mid;end,end
   A(end+1,:)=aa;b(end+1,1)=bb-rr; %#ok<AGROW>
  end
 end
end
end

function f=cone_end45(r,v,A,b,L,u,H)
% Certified terminal cone lower bound from vector Taylor balls. Not
% a certificate of cone invariance in the interior of the hold; actual
% physical safety is certified separately by common exact-capsule planes.
f=inf;
for j=1:size(r,2)
 aa=A(:,:,j)*u+b(:,j);pc=r(1:3,j)+H*v(:,j)+H^2*aa/2;vc=v(:,j)+H*aa;er=L(j)*H^3/6;ev=L(j)*H^2/2;
 gg=max(0,norm(pc)-er)^2-r(4,j)^2;if gg<=0,f=-inf;return;end
 z=pc'*vc-norm(pc)*ev-norm(vc)*er-er*ev+sqrt(gg)*max(0,norm(vc)-ev);f=min([f;gg;z]);
end
end

function [me,phys,err]=rows_audit45(x,u,P,H,pl,dyn,T,Td,method,r0,v0,Ac,bc,Lc,parts,G,h,v,A0,b0,L,ac)
% Audit independent original ODE; no numerical samples used to certify.
if dyn,xx=[x;T;Td];else,xx=x;end
[t,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,9),xx,odeset('RelTol',1e-10,'AbsTol',1e-12));
phys=inf;me=NaN;err=-inf;acc=A0*u+b0;
for j=1:numel(t)
 y=Y(j,1:19)';if dyn,ut=[Y(j,20);u(2:4)];else,ut=u;end
 [hh,vv,~,~,~,~,~,names,~]=directional_data41(y,P,H,pl); %#ok<ASGLU>
 [~,dd]=CBF_COMMON_MODEL(y,ut,P);ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(dd.pTdot)^2-ut(1)*dot(y(14:16),dd.b3));
 phys=min([phys;hh;ten-.05;ut(1);20-ut(1);1-abs(ut(2:4))]);
 tl=t(j);err=max([err;h+tl*v+.5*tl^2*acc-L*tl^3/6-hh;abs(vv-v-tl*acc)-L*tl^2/2]);
end
if method<=4,me=min([hh;terminal_scalar45(hh,vv,ac,method)]);elseif method==6,me=min([hh;soft45(terminal_scalar45(hh,vv,ac,3))]);else
 idx=[find(startsWith(names,'GROUND'));numel(hh)-1;numel(hh)];[rr,vr,AR,br]=cone_parts45(y,P,G,parts,H,ut,ut,false,0,0);cm=cone_rows45(rr,vr,AR,br);me=min([hh(idx);vv(idx)+4*hh(idx);cm]);
end
end

function r=partwise_candidates45(P,H)
% General original-state comparison, full box. Each CT inequality is a
% candidate; a negative dual excludes only those rows. DT certificate
% preserves the physical set throughout one hold and candidate endpoint
% membership, not joint recursion. D2T current thrust is never optimized.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;kernel_path24();
lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);methods={'DIRECT_HOCBF','BACKSTEP_ZERO_V','SIGNED_ENERGY','RECTIFIED_QUADRATIC','COLLISION_CONE','SOFTMIN_SIGNED'};rows=cell(0,30);audit=cell(0,11);bad=false;count=zeros(2,6);
for k=1:size(sc,1)
 x=sc{k,2};parts=sc{k,4};nomraw=sc{k,3};pl=com_planes40(x,P,G,parts,o);[h,v,Ar,br,~,~,~,names,ac]=directional_data41(x,P,H,pl);
 idx=[find(startsWith(names,'GROUND'));numel(h)-1;numel(h)];
 for dyn=[false true]
  T=mg;Td=0;A0=Ar;b0=br;lo=[0;-1;-1;-1];hi=[20;1;1;1];nom=nomraw;
  if dyn
   if strcmp(sc{k,1},'zero_thrust'),T=0;end
   K=CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20]);if ~K.ok,continue;end
   lo(1)=K.nu(1);hi(1)=K.nu(2);nom=[2*(nomraw(1)-T-H*Td)/H^2;nomraw(2:4)];b0=br+Ar(:,1)*T;A0(:,1)=0;
  end
  S=max(1,max(abs(lo),abs(hi)));nom=min(hi,max(lo,nom));[~,dd]=CBF_COMMON_MODEL(x,zeros(4,1),P);at=[-P.mL/(P.m+P.mL)*dot(x(14:16),dd.b3),0,0,0];bt=P.mL/(P.m+P.mL)*P.m*P.cableL*norm(dd.pTdot)^2-.05;
  if dyn,bt=bt+at(1)*T;at(1)=0;end
  [L,At,Bt]=jerk_box42(x,P,H,pl,lo,hi,dyn,T,Td,true);[AP,BP]=hold_phys45(h,v,A0,b0,L,H);[rr,vr,Ac,bc,Lc]=cone_parts45(x,P,G,parts,H,lo,hi,dyn,T,Td);
  for method=1:6
   tm=tic;
   if method<=4,[mem,A,b]=rows45(h,v,A0,b0,ac,method);elseif method==6
    [mm,AA,bb]=rows45(h,v,A0,b0,ac,3);B=mm(numel(h)+1:end);[z,w]=soft45(B);mem=[h;z];A=w'*AA;b=w'*(bb-4*B)+4*z;
   else
    [mm,A,b]=rows45(h(idx),v(idx),A0(idx,:),b0(idx),ac(idx),1);[cm,CA,Cb]=cone_rows45(rr,vr,Ac,bc);mem=[mm;cm];A=[A;CA];b=[b;Cb];
   end
   % Add necessary zero-rate boundary tangency without claiming sufficiency.
   tang=find(abs(h)<=1e-10&abs(v)<=1e-10);A=[A;at;A0(tang,:)];b=[b;bt;b0(tang)];member=min(mem)>=-1e-10;
   [mu,du,dg,beta]=review_dual38(A,b,lo,hi,lp);[u,info]=repair43(A,b,lo,hi,nom,S,qp,lp);ctms=1000*toc(tm);ctOK=~isempty(u);ctCost=info.cost;
   if isfinite(mu)&&isfinite(du),bad=bad||mu>du+1e-6;end
   if ctOK,bad=bad||min(A*u+b)<-1e-6;end
   if du< -1e-8
    [~,jj]=max(beta);audit(end+1,:)={sc{k,1},dyn,methods{method},'CT',mu,du,dg,jj,beta(jj),b(jj),norm(A(jj,:))}; %#ok<AGROW>
   end
   tm=tic;
   if method<=4,[AE,BE]=terminal_rows45(h,v,A0,b0,L,ac,H,lo,hi,method);elseif method==6
    [AE,BE]=terminal_rows45(h-log(numel(h))/30,v,A0,b0,L,ac,H,lo,hi,3);
   else
    % Cone point rows are a proposal, not a native DT cone QP. True
    % terminal cone checked by vector bound below, no fallback claim.
    [AE,BE]=terminal_rows45(h(idx),v(idx),A0(idx,:),b0(idx),L(idx),ac(idx),H,lo,hi,1);AE=[AE;CA];BE=[BE;Cb];
   end
   AD=[AP;At;AE];BD=[BP;Bt;BE];[dmu,ddu,ddg,dbeta]=review_dual38(AD,BD,lo,hi,lp);[ud,di]=repair43(AD,BD,lo,hi,nom,S,qp,lp);dtms=1000*toc(tm);ok=~isempty(ud);cert=false;lower=NaN;me=NaN;ph=NaN;err=NaN;endGate=NaN;
   if isfinite(dmu)&&isfinite(ddu),bad=bad||dmu>ddu+1e-6;end
   if ddu< -1e-8
    [~,jj]=max(dbeta);audit(end+1,:)={sc{k,1},dyn,methods{method},'DT',dmu,ddu,ddg,jj,dbeta(jj),BD(jj),norm(AD(jj,:))}; %#ok<AGROW>
   end
   if ok
    lower=min(AD*ud+BD);cert=member&&lower>=-1e-10;
    if dyn,cert=cert&&CBF_REAL_D2T_INPUT_KERNEL(T,Td,H,[0;20],ud(1));end
    if method==5,endGate=cone_end45(rr,vr,Ac,bc,Lc,ud,H);cert=cert&&endGate>=0;end
    if cert
     [me,ph,err]=rows_audit45(x,ud,P,H,pl,dyn,T,Td,method,rr,vr,Ac,bc,Lc,parts,G,h,v,A0,b0,L,ac);bad=bad||me<-1e-7||ph<-1e-7||err>1e-7;count(1+dyn,method)=count(1+dyn,method)+1;
    end
   end
   rows(end+1,:)={sc{k,1},dyn,methods{method},H,T,Td,min(h),min(mem),member,mu,du,dg,ctOK,ctCost,ctms,numel(b),dmu,ddu,ddg,ok,cert,lower,endGate,me,ph,err,di.cost,dtms,numel(BD),max(L)}; %#ok<AGROW>
  end
 end
end
r=struct('passed',~bad&&any(count(:)>0),'scope','Same original states, physical box, full body/load/cable geometry; CT candidate rows (including softmin) and explicit full-box Farkas dual, not general invariant sets. DT whole-hold physical Bernstein/tension and terminal candidate set; cone uses covering balls, CT proposal plus separate DT terminal gate. D2T actual polynomial hold and production thrust kernel. No recursive/global guarantee; finite samples audit only.','counts',count,'cases',cell2table(rows,'VariableNames',{'Case','D2T','Method','H','T0','Td0','PhysicalPlaneMin','MemberMin','Member','CTMargin','CTDualUpper','CTDualGap','CTCandidate','CTCost','CTmsWithDual','CTRows','DTMargin','DTDualUpper','DTDualGap','DTCandidate','DTOneHold','DTMinRow','ConeEndLower','NumericEndMember','NumericPhysicalMin','TaylorExcess','DTCost','DTmsWithDual','DTRows','MaxJerk'}),'audit',cell2table(audit,'VariableNames',{'Case','D2T','Method','TimeMode','PrimalMargin','DualUpper','DualGap','LargestDualRow','Weight','RowDrift','RowNorm'}));
end

function [x,u,v,acc,Td]=vertical_state45(p,v0,k,H,dt,dyn,t,P)
% Exact physical vertical load/body manifold, zero swing, fixed attitude.
% For DT D2T choose one exact sampled triple-integrator mode, not the CT
% feedback evaluated once. No COM coordinate used here.
M=P.m+P.mL;c=modal_design44(P,H,dt,dyn,true,2,[k k+1 k+2]);
if dt
 N=floor(t/H+1e-10);s=max(0,t-N*H);r=c.r(1);vK=r^N*v0;d=c.d(1);p=p+d*(v0-vK);
 if dyn,a=c.a(1)*vK;j=c.j(1)*vK;w=c.w(1)*vK;else,a=(r-1)*vK/H;j=0;w=0;end
 p=p+s*vK+s^2*a/2+s^3*j/6+s^4*w/24;v=vK+s*a+s^2*j/2+s^3*w/6;acc=a+s*j+s^2*w/2;Td=M*(j+s*w);nu=M*w;
else
 v=v0*exp(-k*t);p=p+(v0-v)/k;acc=-k*v;Td=M*k^2*v;nu=-M*k^3*v;
end
x=hover(P);x(10)=p;x(13)=v;T=M*(P.gravity+acc);u=[T;0;0;0];if dyn,x=[x;T;Td];u(1)=nu;end
end

function r=vertical_joint45(P,H)
% Restricted but exact theorem for each candidate. Common C: all part
% plane margins h>=d[-n_z*v]_+, |v|<=Vmax, and symmetric backstep
% adds h>=v_n^2/(2*a). Fixed heading/vertical zero-swing exact manifold.
% Cone ray-safe subset is also invariant, but misses safe finite stops.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,30);bad=false;cnt=0;k=2;a=4;Vmax=1.5;M=P.m+P.mL;
for dt=[false true],for dyn=[false true]
 c=modal_design44(P,H,dt,dyn,true,2,[k k+1 k+2]);if dt,d=c.d(1);else,d=1/k;end
 % Uniform actuator and monotonic velocity proof over v in [-Vmax,Vmax].
 if dt&&dyn,coef=[c.a(1),c.a(1)+H*c.j(1)/2,c.r(1)*c.a(1)];nu=M*abs(c.w(1))*Vmax;
 elseif dt,coef=(c.r(1)-1)/H;nu=0;
 else,coef=-k;nu=M*k^3*Vmax;end
 aa=max(abs(coef))*Vmax;Th=[M*(P.gravity-aa),M*(P.gravity+aa)];designOK=all(coef<0)&&Th(1)>=.05*M/P.mL&&Th(2)<=20&&nu<=1000&&d>=Vmax/(2*a);
 bad=bad||~designOK;
 for gap=[.15 .5 1 2],env=env45(P,G,gap);n=env.n;nl=n(3,:)';pL=[0;0;4];pQ=pL+[0;0;P.cableL];
  h0=min([n'*pL-G.loadSafetyRadius,n'*pQ-G.droneSafetyRadius,min(n'*pL,n'*pQ)-G.cableSafetyRadius],[],2)-env.b;
  for v0=[-1.5 -1 -.5 -.2 -.05 .05 .2 .5 1 1.5]
   B=h0-d*max(0,-nl*v0);common=designOK&&min(B)>=0;sym=common&&min(h0-(nl*v0).^2/(2*a))>=0;mins=nan(1,4);minCT=nan(1,4);minPhysical=NaN;minTail=NaN;odeErr=NaN;coneRay=false;coneReject=false;coneMin=NaN;coneProofMin=NaN;done=0;sm=common&&min(B)>=log(numel(B))/30;smMin=NaN;smRow=NaN;oracle=NaN;
   if ~dyn
    amax=20/M-P.gravity;amin=P.gravity-.05/P.mL;ab=amax;if v0>0,ab=amin;end;s0=abs(v0);
    if dt,N=floor(s0/(ab*H));rr=s0-N*ab*H;Dopt=N*H*s0-.5*ab*(N*H)^2+.5*H*rr;else,Dopt=s0^2/(2*ab);end
    oracle=min(h0-max(0,-sign(v0)*nl)*Dopt);
   end
   % Exact ray clearance for a lateral sphere; opposing on-axis sphere
   % is placed beyond physical terminal, so cone rejects a viable stop.
   side=obs([2;0;5],.4);target=4+sign(v0)*(P.cableL+abs(v0)*d+3);ahead=obs([0;0;target],.4);
   [x0,u0]=vertical_state45(4,v0,k,H,dt,dyn,0,P);[rr,vr,Ac,bc]=cone_parts45(x0(1:19),P,G,side,H,[0;-1;-1;-1],[20;1;1;1],false,0,0);cm=cone_rows45(rr,vr,Ac,bc);coneRay=min(cm)>=0;
   [rr,vr,Ac,bc]=cone_parts45(x0(1:19),P,G,ahead,H,[0;-1;-1;-1],[20;1;1;1],false,0,0);cm=cone_rows45(rr,vr,Ac,bc);coneReject=min(cm)<0;
   if common
    cnt=cnt+1;mins=inf(1,4);minCT=inf(1,4);minPhysical=inf;minTail=inf;coneMin=inf;coneProofMin=inf;smMin=inf;smRow=inf;
    for t=linspace(0,10*H,21)
     [x,u,v,acc]=vertical_state45(4,v0,k,H,dt,dyn,t,P);shift=x(10)-4;h=h0+nl*shift;vv=nl*v;dd=nl*acc;
     minPhysical=min(minPhysical,min(h));if ~dt||abs(t/H-round(t/H))<1e-8,minTail=min(minTail,min(h-d*max(0,-vv)));end
     for method=1:4
      [me,~,b]=rows45(h,vv,zeros(numel(h),4),dd,a*ones(size(h)),method);mins(method)=min(mins(method),min(me));minCT(method)=min(minCT(method),min(b));
     end
     [mm,~,bb]=rows45(h,vv,zeros(numel(h),4),dd,a*ones(size(h)),3);B3=mm(numel(h)+1:end);[sf,sw]=soft45(B3);smMin=min(smMin,sf);smRow=min(smRow,sw'*(bb-4*B3)+4*sf);
     if dyn,T=x(20);else,T=u(1);end
     minPhysical=min([minPhysical;T;20-T;P.mL/M*T-.05]);
     [rr,vr,Ac,bc]=cone_parts45(x(1:19),P,G,side,H,[T;0;0;0],[T;0;0;0],false,0,0);cm=cone_rows45(rr,vr,Ac,bc);coneMin=min(coneMin,min(cm));
     % Infinite straight ray along vertical direction (lateral x=2).
     for jj=1:size(rr,2),p=rr(1:3,jj);z=max(0,-sign(v0)*p(3));coneProofMin=min(coneProofMin,norm(p+sign(v0)*z*[0;0;1])-rr(4,jj));end
    end
    if dt,f=@(t,y)actual43(t,y,u0,P,dyn);else,f=@(t,y)vertical_rhs45(t,y,4,v0,k,H,dyn,P);end
    [~,Y]=ode45(f,[0 H],x0,odeset('RelTol',1e-11,'AbsTol',1e-13));x1=vertical_state45(4,v0,k,H,dt,dyn,H,P);odeErr=norm(Y(end,:)'-x1,inf);done=10;
    use=[1 3 4];if sym,use=[1 2 3 4];end
    bad=bad||minPhysical<-1e-8||minTail<-1e-8||min(mins(use))<-1e-8||odeErr>1e-8||~coneRay||~coneReject||coneProofMin<0||coneMin<-1e-8;
    if ~dt,bad=bad||min(minCT(use))<-1e-8;end
    if sm,bad=bad||smMin<-1e-8||(~dt&&smRow<-1e-8);end
    if ~dyn,bad=bad||oracle<-1e-8;end
   end
   rows(end+1,:)={dt,dyn,H,gap,v0,d,designOK,common,sym,coneRay,coneReject,min(B),mins(1),mins(2),mins(3),mins(4),minCT(1),minCT(2),minCT(3),minCT(4),minPhysical,minTail,coneMin,coneProofMin,odeErr,done,sm,smMin,smRow,oracle}; %#ok<AGROW>
  end
 end
end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact vertical zero-swing original-model invariant subfamily. Direct HOCBF, signed energy, rectified candidate on common exact signed stopping set; symmetric backstep requires extra initial energy; softmin has log(N)/30 buffer. RAW exact CT / DT monotone-stop benchmark included. CT witness satisfies differential rows; DT witness preserves endpoint sets and physical safety between samples. Cone ray-safe lateral sphere subset; on-axis safe finite stop excluded. RAW/D2T distinct exact laws. No general 3D guarantee.','cases',cell2table(rows,'VariableNames',{'DT','D2T','H','FixedGap','Speed','TailCoeff','ActuatorDesignOK','CommonInvariantMember','SymmetricMember','ConeRayMember','ConeRejectsSafeStop','InitialTailMin','DirectMin','BackstepMin','EnergyMin','RectifiedMin','CTDirectRowMin','CTBackstepRowMin','CTEnergyRowMin','CTRectifiedRowMin','PhysicalMin','TailMin','ConeMin','ConeRayClearance','ODEError','AnalyticCycles','SoftminMember','SoftminMin','CTSoftminRowMin','RAWMonotoneStopMargin'}));
end

function dy=vertical_rhs45(t,y,p,v,k,H,dyn,P)
[~,u]=vertical_state45(p,v,k,H,false,dyn,t,P);dy=actual43(t,y,u,P,dyn);
end

function r=flat_held_gate45(P,H)
% Direct CT family does NOT imply a held-input invariant set. Compare
% actual RAW/D2T hold from certified members with ideal CT. Separately
% try existing proven REV044 DT predecessor. No recovery of a flat lift.
G=CBF_COMMON_GEOMETRY(P);env=env45(P,G,2);k=.35*[1 1.7 2.6 3.7 5];D=directions42();rows=cell(0,10);bad=false;cnt=0;
for d=1:size(D,2),for sp=[.05 .2 .5 1 1.5]
 Z=[sp*D(:,d)';zeros(4,3)];p=[0;0;4];mem=flat_member45(p,Z,k,P,env);if mem<0,continue;end
 [x,u,ud]=flat_state45(p,Z,k,P);[pn,zn]=flat_flow45(p,Z,k,H);xn=flat_state45(pn,zn,k,P);c=full_design44(P,H,true);
 for dyn=[false true]
  if dyn,y=x;uu=ud;else,y=x(1:19);uu=u;end
  [~,Y]=ode45(@(t,z)actual43(t,z,uu,P,dyn),linspace(0,H,9),y,odeset('RelTol',1e-11,'AbsTol',1e-13));y1=Y(end,:)';er=norm(y1-xn(1:numel(y1)),inf);gate=false;endmem=NaN;gm=NaN;initial=false;
  if dyn&&c.valid
   initial=min(modal_member44(x,c,P,env))>=0;[gate,res]=modal_candidate44(x,uu,c,P,env);gm=min(res);endmem=min(modal_member44(y1,c,P,env));bad=bad||(gate&&endmem<-1e-7);
  end
  cnt=cnt+1;rows(end+1,:)={d,sp,dyn,H,mem,er,initial,gate,gm,endmem}; %#ok<AGROW>
 end
end,end
r=struct('passed',~bad&&cnt>0,'scope','Actual held RAW/D2T from CT direct-load certified states. Logs mismatch; no flat-family ZOH invariance claim. D2T can separately gate successor into REV044 proven fixed-cone DT kernel; candidate gate conditional on its hypotheses.','cases',cell2table(rows,'VariableNames',{'Direction','Speed','D2T','H','CTMemberMargin','HeldVsCTError','InitialCOM_DTMember','COM_DTGate','COM_DTGateMin','NumericEndCOM_DTMember'}));
end

function r=direct_authority45(P,H)
% Exact noncollocated force decomposition and physical decoupling ranks.
% F=T*b has three virtual components, but only scalar T is instantaneous.
% D2T load fourth derivative has rank <=1 (all new-input terms parallel q).
rows=cell(0,12);bad=false;M=P.m+P.mL;I=P.m*P.cableL;
for k=1:100
 x=sample(P,k);T=2+16*rand;Td=4*(2*rand-1);u=[T;.2*randn(3,1)];[dx,d]=CBF_COMMON_MODEL(x,u,P);q=x(14:16);qd=d.pTdot;b=d.b3;om=x(5:7);R=rot44(x(1:4));bd=R*cross(om,[0;0;1]);Btau=R*[0 1/P.J(2) 0;-1/P.J(1) 0 0;0 0 0];
 qa=-(eye(3)-q*q')*b/I;qb=-norm(qd)^2*q;qdd=T*qa+qb;g=(T*q'*b-I*norm(qd)^2)/M;
 F=q*(M*g+I*norm(qd)^2)-I*(qdd+norm(qd)^2*q);fe=norm(F-T*b);ae=norm(dx(11:13)-(-P.gravity*[0;0;1]+g*q));
 Araw=q*(q'*b)/M;Ad2=q*[q'*b,T*q'*Btau]/M;rankraw=rank(Araw,1e-9);rankD2=rank(Ad2,1e-9);
 % Direct load snap exact affine difference, with q''' from the model.
 [s0,j0]=load_snap45(x,T,Td,zeros(4,1),P);w=[3*randn;.3*randn(3,1)];[s1,j1]=load_snap45(x,T,Td,w,P);se=norm(s1-s0-Ad2*w);je=norm(j1-j0);
 bad=bad||fe>1e-10||ae>1e-10||se>1e-9||je>1e-10||rankraw>1||rankD2>1;
 rows(end+1,:)={k,H,T,Td,norm(qd),rankraw,rankD2,fe,ae,se,je,norm(Ad2)}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact direct-load noncollocated virtual force inverse, actual RAW acceleration rank <=1 and actual D2T snap rank <=1. The full virtual force cannot be substituted for real torque/thrust; no six-dimensional input linearization claim. Algebraic audit at 100 original-model states.','cases',cell2table(rows,'VariableNames',{'Case','H','T','Td','CableRate','RAWAccelRank','D2TSnapRank','ForceInverseError','LoadAccelError','SnapAffineError','JerkInputError','SnapAuthorityNorm'}));
end

function [s,j]=load_snap45(x,T,Td,u,P)
q=x(14:16);qd=cross(x(17:19),q);R=rot44(x(1:4));b=R(:,3);om=x(5:7);ez=[0;0;1];bd=R*cross(om,ez);od=(u(2:4)-cross(om,P.J(:).*om))./P.J(:);bdd=R*(cross(od,ez)+cross(om,cross(om,ez)));I=P.m*P.cableL;M=P.m+P.mL;
Q=eye(3)-q*q';Qd=-qd*q'-q*qd';qdd=-T/I*Q*b-norm(qd)^2*q;qddd=-Td/I*Q*b-T/I*(Qd*b+Q*bd)-2*(qd'*qdd)*q-norm(qd)^2*qd;
g=(T*q'*b-I*norm(qd)^2)/M;gd=(Td*q'*b+T*(qd'*b+q'*bd)-2*I*qd'*qdd)/M;
gdd=(u(1)*q'*b+2*Td*(qd'*b+q'*bd)+T*(qdd'*b+2*qd'*bd+q'*bdd)-2*I*(qdd'*qdd+qd'*qddd))/M;
j=gd*q+g*qd;s=gdd*q+2*gd*qd+g*qdd;
end

function [z,w]=soft45(B)
beta=30;m=min(B);e=exp(-beta*(B-m));w=e/sum(e);z=m-log(sum(e))/beta;
end


% REV046: direct-load physical-state lift, mixed authority and certified gates.
function m=mixed46(x,u,P)
% On the physical manifold |q|=1, wc'q=0, |Q|=1, no disturbances.
q=x(14:16);v=cross(x(17:19),q);R=rot44(x(1:4));om=x(5:7);ez=[0;0;1];b=R(:,3);bd=R*cross(om,ez);T=x(20);Td=x(21);I=P.m*P.cableL;M=P.m+P.mL;
od=(u(2:4)-cross(om,P.J(:).*om))./P.J(:);bdd=R*(cross(od,ez)+cross(om,cross(om,ez)));F=T*b;Fd=Td*b+T*bd;Fdd=u(1)*b+2*Td*bd+T*bdd;
Q=eye(3)-q*q';Qd=-v*q'-q*v';s=v'*v;a=-Q*F/I-s*q;sd=2*v'*a;j=-(Qd*F+Q*Fd)/I-sd*q-s*v;
Qdd=-a*q'-2*v*v'-q*a';sdd=2*(a'*a+v'*j);d4=-(Qdd*F+2*Qd*Fd+Q*Fdd)/I-sdd*q-2*sd*v-s*a;
g=(q'*F-I*s)/M;gd=(v'*F+q'*Fd-I*sd)/M;gdd=(a'*F+2*v'*Fd+q'*Fdd-I*sdd)/M;
m=struct('q',q,'qd',v,'qdd',a,'q3',j,'q4',d4,'g',g,'gd',gd,'gdd',gdd,'p2',g*q-P.gravity*ez,'p3',gd*q+g*v,'p4',gdd*q+2*gd*v+g*a,'Fdd',Fdd);
end

function [Z,hf,eta,err,valid]=inverse46(x,k,ky,P)
% Free scalar gamma'' and gamma''' select the minimum Euclidean modal norm.
% This is a lift, NOT a state reset or an assumption of arbitrary snap.
Z=zeros(5,3);hf=zeros(3,1);eta=hf;err=inf;valid=false;
if abs(norm(x(1:4))-1)>1e-8||abs(norm(x(14:16))-1)>1e-8||abs(x(14:16)'*x(17:19))>1e-8||x(20)<=0,return;end
m=mixed46(x,zeros(4,1),P);R=rot44(x(1:4));if m.g>=0||R(3,3)<=0,return;end
S=bsxfun(@power,-k(:)',(0:4)');Y=[x(11:13)';m.p2';m.p3';(2*m.gd*m.qd+m.g*m.qdd)';(3*m.gd*m.qdd+m.g*m.q3)'];
D1=[zeros(3,3);m.q';3*m.qd'];D2=[zeros(4,3);m.q'];Z0=S\Y;W1=S\D1;W2=S\D2;U=[W1(:),W2(:)];w=U\(-Z0(:));Z=Z0+w(1)*W1+w(2)*W2;
% Heading chart: b2 perpendicular to horizontal h; choose sign so b x h is b2.
b2=R(:,2);h=[b2(2);-b2(1);0];if norm(h)<1e-10,return;end;h=h/norm(h);hp=cross([0;0;1],h);b2d=R*cross(x(5:7),[0;1;0]);rate=-(b2d'*h)/(b2'*hp);hf=h+rate/ky*hp;eta=h-hf;
[a,ok]=jet46(Z,k,hf,eta,ky,P,false);if ~ok,return;end
[y,~,~]=state46(x(8:10),Z,k,hf,eta,ky,P,a);if y(1:4)'*x(1:4)<0,y(1:4)=-y(1:4);end;err=norm(y-x,inf);valid=err<1e-7;
end

function [a,ok]=jet46(Z,k,hf,eta,ky,P,box,span)
% All-time nested component boxes of decaying velocity modes and heading mode.
if nargin<8,span=inf;end
A=cell(3,1);hd=cell(3,1);
for j=1:3
 A{j}=zeros(5,2);hd{j}=zeros(3,2);
 for l=1:5,w=((-k(:)).^l).*Z(:,j)/factorial(l-1);if box,ws=w.*exp(-k(:)*span);A{j}(l,:)=[sum(min(ws,w)),sum(max(ws,w))];else,A{j}(l,:)=sum(w)*[1 1];end,end
 for l=1:3,w=(-ky)^(l-1)*eta(j)/factorial(l-1);if box,ws=w*exp(-ky*span);hd{j}(l,:)=[min(ws,w),max(ws,w)];else,hd{j}(l,:)=w*[1 1];end,end
 hd{j}(1,:)=hd{j}(1,:)+hf(j);
end
A{3}(1,:)=A{3}(1,:)+P.gravity;ok=false;a=[];
try
 [q,N]=normal_interval41(A,5);F=cell(3,1);
 for j=1:3,q{j}=-q{j}(:,[2 1]);F{j}=(P.m+P.mL)*A{j}(1:3,:)-P.m*P.cableL*(q{j}(3:5,[2 1]).*[2;6;12]);end
 [b,T]=normal_interval41(F,3);[b2,~]=normal_interval41(i18cross(b,hd,3),3);b1=i18cross(b2,b,3);C={b1,b2,b};om=cell(3,1);Jom=cell(3,1);
 for j=1:3,jj=mod(j,3)+1;ll=mod(j+1,3)+1;col=C{jj};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end;om{j}=i18dot(C{ll},dc,2);Jom{j}=P.J(j)*om{j};end
 gy=i18cross(om,Jom,1);tau=zeros(3,2);for j=1:3,tau(j,:)=P.J(j)*om{j}(2,:)+gy{j}(1,:);end
 a=struct('q',{q},'eta',N,'T',T,'b',{b},'cols',{C},'omega',{om},'tau',tau);ok=true;
catch ME
 if ~any(strcmp(ME.identifier,{'CBFMethod:IntervalSqrt','CBFMethod:IntervalDenominator'})),rethrow(ME);end
end
end

function [x,u,ud]=state46(p,Z,k,hf,eta,ky,P,a)
if nargin<8,[a,ok]=jet46(Z,k,hf,eta,ky,P,false);assert(ok,'CBF46:Point','Flat lift point invalid');end
R=zeros(3);om=zeros(3,1);q=zeros(3,1);qd=q;
for j=1:3,col=a.cols{j};for l=1:3,R(l,j)=mean(col{l}(1,:));end;om(j)=mean(a.omega{j}(1,:));q(j)=mean(a.q{j}(1,:));qd(j)=mean(a.q{j}(2,:));end
% Quaternion via largest diagonal branch, also valid near yaw pi.
[~,ix]=max([1+trace(R),1+2*R(1,1)-trace(R),1+2*R(2,2)-trace(R),1+2*R(3,3)-trace(R)]);Q=zeros(4,1);
if ix==1,Q(1)=.5*sqrt(max(0,1+trace(R)));Q(2:4)=[R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)]/(4*Q(1));else
 j=ix-1;l=mod(j,3)+1;m=mod(j+1,3)+1;Q(ix)=.5*sqrt(max(0,1+2*R(j,j)-trace(R)));Q(1)=(R(m,l)-R(l,m))/(4*Q(ix));Q(l+1)=(R(l,j)+R(j,l))/(4*Q(ix));Q(m+1)=(R(m,j)+R(j,m))/(4*Q(ix));end
Q=Q/norm(Q);x=[Q;om;p;sum(Z,1)';q;cross(q,qd);mean(a.T(1,:));mean(a.T(2,:))];u=[x(20);mean(a.tau,2)];ud=[2*mean(a.T(3,:));u(2:4)];
end

function [me,alt,phys]=member46(p,Z,k,hf,eta,ky,P,env,span)
% Direct load, per-part interval tail; no COM coordinate. Additional
% alternative-CBF membership on this invariant lifted policy subset only.
if nargin<9,span=inf;end
[a,ok]=jet46(Z,k,hf,eta,ky,P,true,span);alt=-inf(1,5);me=-inf;phys=-inf;if ~ok,return;end
G=env.G;phys=[a.b{3}(1,1)-cosd(40);-a.q{3}(1,2)-.5;P.mL*a.eta(1,1)-.05;a.T(1,1);20-a.T(1,2);1-max(abs(a.tau),[],'all');1000-2*max(abs(a.T(3,:)))];
me=min(phys);alt=inf(1,5);N=4*size(env.n,2);lambda=4;mu=.5;kk=2;
for j=1:size(env.n,2)
 n=env.n(:,j);hL=n'*p+sum(min(0,Z*n).*(1-exp(-k(:)*span))./k(:))-env.b(j);qq=i18proj(a.q,n,4);
 for part=1:4
  if part==1,s=0;rad=G.loadSafetyRadius;elseif part==2,s=-P.cableL;rad=G.droneSafetyRadius;elseif part==3,s=0;rad=G.cableSafetyRadius;else,s=-P.cableL;rad=G.cableSafetyRadius;end
  hh=hL+min(s*qq(1,:))-rad;me=min(me,hh);V=zeros(1,3);
  for l=1:3,w=((-k(:)).^(l-1)).*(Z*n);ws=w.*exp(-k(:)*span);iv=[sum(min(ws,w)),sum(max(ws,w))]+i18scale(qq(l+1,:),s*factorial(l));V(l)=max(abs(iv));end
  % HOCBF stages through order 3, strict-feedback backstep, signed energy,
  % recursive rectification of all three stages, softmin sufficient reserve.
  v=V(1);ac=V(2);jr=V(3);s1=lambda*hh-v;s2=lambda^2*hh-2*lambda*v-ac;s3=lambda^3*hh-3*lambda^2*v-3*lambda*ac-jr;
  e2=ac+mu+kk*v;e3=jr+kk*ac+v+kk*e2;
  er=hh-(v^2+e2^2+e3^2)/(2*mu);en=hh-v^2/(2*mu);re=hh-(max(0,-s1)^2+max(0,-s2)^2+max(0,-s3)^2)/(2*mu);
  alt=min(alt,[min([hh,s1,s2,s3]),er,en,re,en-log(N)/30]);
 end
end
% For each alternative, intersect with direct invariant policy family.
% The bounds are nested, hence the alternative membership is maintained.
alt=min(alt,me);
end

function [pn,zn,en]=flow46(p,Z,k,eta,ky,t)
[pn,zn]=flat_flow45(p,Z,k,t);en=exp(-ky*t)*eta;
end
function dy=rhs46(t,y,p,Z,k,hf,eta,ky,P,dyn)
[pn,zn,en]=flow46(p,Z,k,eta,ky,t);[~,u,ud]=state46(pn,zn,k,hf,en,ky,P);if dyn,u=ud;end;dy=actual43(t,y,u,P,dyn);
end

function [bound,alt,ncells]=segmented46(p,Z,k,hf,eta,ky,P,env)
% Exact real-arithmetic enclosure on every interval and final infinite tail.
% A retained suffix of the certified partition proves invariance in lifted
% phase space, NOT necessarily membership under a newly anchored grid.
% The input is the same smooth reconstructed control on all intervals.
knots=[0 .025 .05 .1 .2 .4 .8 1.6 3.2 6.4 12.8 25.6 inf];bound=inf;alt=inf(1,5);ncells=0;
for i=1:numel(knots)-1
 [pn,zn,en]=flow46(p,Z,k,eta,ky,knots(i));[a,b]=member46(pn,zn,k,hf,en,ky,P,env,knots(i+1)-knots(i));bound=min(bound,a);alt=min(alt,b);ncells=ncells+1;
 if bound<0,break;end
end
end

function r=direct_state_inverse46(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,23);bad=false;cnt=0;sgcnt=0;mg=(P.m+P.mL)*P.gravity;ky=2;
% Independent physical states: small and large tilt/rate, all directions,
% varying heading, actual T and Tdot, not generated from the tested modes.
for gap=[.5 2],env=env45(P,G,gap);for amp=[0 .002 .01 .05 .2 1],for dir=1:3,for sp=[.05 .2 .5 1]
 x=sample(P,2);x(8:10)=[0;0;4];R=rot44(x(1:4));b=R(:,3);Q=[1+b(3);-b(2);b(1);0];Q=Q/norm(Q);Q=[1;0;0;0]+amp*(Q-[1;0;0;0]);Q=Q/norm(Q);yaw=.7*dir;Qy=[cos(yaw/2);0;0;sin(yaw/2)];Q=[Qy(1)*Q(1)-Qy(2:4)'*Q(2:4);Qy(1)*Q(2:4)+Q(1)*Qy(2:4)+cross(Qy(2:4),Q(2:4))];x(1:4)=Q;x(5:7)=amp*x(5:7);q=[0;0;-1]+amp*(x(14:16)-[0;0;-1]);q=q/norm(q);w=amp*x(17:19);x(14:16)=q;x(17:19)=w-q*(q'*w);d=eye(3);x(11:13)=sp*d(:,dir);x=[x;mg+amp*(2*rand-1);amp*(2*rand-1)];
 for gain=[.35 .6],k=gain*[1 1.7 2.6 3.7 5];tm=tic;[Z,hf,eta,e,ok]=inverse46(x,k,ky,P);me=-inf;alt=-inf(1,5);odeerr=NaN;mn=NaN;ctms=NaN;rawerr=NaN;
 sg=-inf;sa=-inf(1,5);ncells=0;sgms=NaN;if ok,[me,alt]=member46(x(8:10),Z,k,hf,eta,ky,P,env);end;ctms=1000*toc(tm);member=ok&&me>=0;tm=tic;if ok,[sg,sa,ncells]=segmented46(x(8:10),Z,k,hf,eta,ky,P,env);end;sgms=1000*toc(tm);sgmem=ok&&sg>=0;sgcnt=sgcnt+sgmem;bad=bad||(member&&~sgmem);
 if member||sgmem
  cnt=cnt+member;p=x(8:10);mn=NaN;old=me;
  if member,mn=inf;
  for t=linspace(0,1,6),[pn,zn,en]=flow46(p,Z,k,eta,ky,t);[m1,a1]=member46(pn,zn,k,hf,en,ky,P,env);mn=min(mn,m1);bad=bad||m1<old-1e-7||any(a1<alt-1e-7);old=m1;end;end
  [pn,zn,en]=flow46(p,Z,k,eta,ky,H);xn=state46(pn,zn,k,hf,en,ky,P);if xn(1:4)'*x(1:4)<0,xn(1:4)=-xn(1:4);end
  [~,Y]=ode45(@(t,y)rhs46(t,y,p,Z,k,hf,eta,ky,P,true),[0 H],x,odeset('RelTol',1e-10,'AbsTol',1e-12));odeerr=norm(Y(end,:)'-xn,inf);
  [~,Y]=ode45(@(t,y)rhs46(t,y,p,Z,k,hf,eta,ky,P,false),[0 H],x(1:19),odeset('RelTol',1e-10,'AbsTol',1e-12));rawerr=norm(Y(end,:)'-xn(1:19),inf);bad=bad||odeerr>1e-7||rawerr>1e-7||(member&&mn<-1e-7);
 end
 bad=bad||~ok;rows(end+1,:)={H,gap,amp,dir,sp,gain,ok,e,member,me,alt(1),alt(2),alt(3),alt(4),alt(5),mn,max(odeerr,rawerr),ctms,sgmem,sg,ncells,sgms,min(sa)}; %#ok<AGROW>
 end
end,end,end,end
r=struct('passed',~bad&&sgcnt>0,'scope','Exact physical-state direct load CT lift, two free axial derivatives minimum modal norm, nonzero heading rate via decaying horizontal heading vector, fixed halfspaces including ground. Infinite future nested boxes or finite partition plus infinite tail certify RAW and D2T continuous controls; segmented proof requires retained suffix/phase; physical projection is controlled invariant, not all states admitted. Five alternative memberships only on common policy subset, not entire superlevel sets or point QP guarantee.','cases',cell2table(rows,'VariableNames',{'H','FixedGap','PerturbScale','Direction','Speed','Gain','InverseOK','InverseError','CertifiedCT','MinBound','HOCBFSubset','BackstepSubset','EnergySubset','RectifiedSubset','SoftminSubset','MinFutureBound','MaxODEError','ConstructionMs','SegmentedCertified','SegmentedBound','SegmentCells','SegmentMs','SegmentAllAlternativeMin'}));
end

function r=mixed_relative_degree46(P,H)
rows=cell(0,11);bad=false;M=P.m+P.mL;I=P.m*P.cableL;
for i=1:120
 x=sample(P,i);T=10^( -2+3*rand);x=[x;T;4*(2*rand-1)];q=x(14:16);E=null(q');R=rot44(x(1:4));K=[q'/M;-E'/I]*R*[0 0 T/P.J(2);0 -T/P.J(1) 0;1 0 0];u=[2*randn;.3*randn(2,1);.2];a=mixed46(x,[0;0;0;u(4)],P);b=mixed46(x,u,P);delta=[b.gdd-a.gdd;E'*(b.q4-a.q4)];det0=T^2/(M*I^2*P.J(1)*P.J(2));er=norm(delta-K*u(1:3));re=norm(K\delta-u(1:3));de=abs(abs(det(K))/det0-1);snap=norm(b.p4-a.p4-q*(b.gdd-a.gdd));force=norm(b.Fdd-M*(b.gdd*q+2*b.gd*b.qd+b.g*b.qdd)+I*b.q4);bad=bad||er>1e-8||re>1e-7||de>1e-8||snap>1e-8||force>1e-8;
 rows(end+1,:)={i,H,T,cond(K),rank(K),de,er,re,snap,force,abs(det(K))}; %#ok<AGROW>
end
r=struct('passed',~bad,'scope','Exact gamma double derivative and two tangent q fourth derivative affine map for D2T, yaw torque held fixed in each comparison. Rank 3 for T>0; singular at T=0, real input bounds retained in subsequent tests. No position output rank-3 claim.','cases',cell2table(rows,'VariableNames',{'Case','H','Thrust','Condition','Rank','DetRelativeError','AffineError','InverseError','LoadSnapRankOneError','ForceDerivativeIdentityError','AbsDet'}));
end

function [A,b,mem]=cascade_rows46(h,v,a,j,S,d,method)
% Per-plane relative-degree-four candidate in D2T. Exact snap affine.
l=4;k=2;mu=.5;psi1=v+l*h;psi2=a+2*l*v+l^2*h;psi3=j+3*l*a+3*l^2*v+l^3*h;
if method==1,mem=[h;psi1;psi2;psi3];A=S;b=d+4*l*j+6*l^2*a+4*l^3*v+l^4*h;
elseif method==2
 e2=a-mu+k*v;jdes=-k*a-v-k*e2;e3=j-jdes;jdesd=-k*j-a-k*(j+k*a);B=h-(v.^2+e2.^2+e3.^2)/(2*mu);mem=[h;B];A=(-e3/mu).*S;b=v-v.*a/mu-e2.*(j+k*a)/mu-e3.*(d-jdesd)/mu+l*B;
elseif method==3
 z1=max(0,-psi1);z2=max(0,-psi2);z3=max(0,-psi3);B=h-(z1.^2+z2.^2+z3.^2)/(2*mu);mem=[h;B];A=(z3/mu).*S;b=v+(z1.*(a+l*v)+z2.*(j+2*l*a+l^2*v)+z3.*(d+3*l*j+3*l^2*a+l^3*v))/mu+l*B;
else,error('CBF46:Method','Invalid cascade method');end
end

function r=cascade_backstepping46(P,H)
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,12);audit=cell(0,8);bad=false;I=P.m*P.cableL;M=P.m+P.mL;ell=I/M;
for z=1:size(sc,1)
 x=sc{z,2};pl=com_planes40(x,P,G,sc{z,4},o);[h,v,Ar,br]=directional_data41(x,P,H,pl);T=mg;Td=0;if strcmp(sc{z,1},'zero_thrust'),T=0;end;y=[x;T;Td];m=mixed46(y,zeros(4,1),P);N=numel(pl);aa=zeros(N+1,1);jj=aa;dd=aa;S=zeros(N+1,4);
 for t=1:N,s=pl(t).offset-ell;n=pl(t).n;aa(t)=n'*(m.p2+s*m.qdd);jj(t)=n'*(m.p3+s*m.q3);dd(t)=n'*(m.p4+s*m.q4);end
 aa(end)=-m.qdd(3);jj(end)=-m.q3(3);dd(end)=-m.q4(3);
 for i=1:4,u=zeros(4,1);u(i)=1;m1=mixed46(y,u,P);for t=1:N,s=pl(t).offset-ell;S(t,i)=pl(t).n'*(m1.p4+s*m1.q4)-dd(t);end;S(end,i)=-m1.q4(3)-dd(end);end
 ids=[1:N,N+2];hh=h(ids);vv=v(ids);AB=Ar(end-1,:);bB=br(end-1);[mb,AB,bB]=rows45(h(end-1),v(end-1),AB,bB,.5,1);lo=[-1000;-1;-1;-1];hi=-lo;lo(1)=max(lo(1),-2*T/H^2);hi(1)=min(hi(1),2*(20-T)/H^2);% current thrust polynomial bounds, no thrust-kernel claim in CT test
 % Include positive tension with two-stage gamma relative-degree-2 HOCBF.
 ten=-P.mL*m.g-.05;tv=-P.mL*m.gd;at=zeros(1,4);for i=1:4,u=zeros(4,1);u(i)=1;m1=mixed46(y,u,P);at(i)=-P.mL*(m1.gdd-m.gdd);end
 bt=-P.mL*m.gdd+8*tv+16*ten;nom=[0;sc{z,3}(2:4)];
 for method=1:3
  tm=tic;[A,b,mem]=cascade_rows46(hh,vv,aa,jj,S,dd,method);A=[A;AB;at];b=[b;bB;bt];member=min([mem;mb;ten;tv+4*ten;T;20-T])>=0;[p,d,g,w]=review_dual38(A,b,lo,hi,lp);[u,info]=repair43(A,b,lo,hi,nom,max(1,max(abs(lo),abs(hi))),qp,lp);res=NaN;if ~isempty(u),res=min(A*u+b);bad=bad||res<-1e-6;end
  if isfinite(p)&&isfinite(d),bad=bad||p>d+1e-6;end
  if d<-1e-8,[~,ix]=max(w);audit(end+1,:)={sc{z,1},method,ix,w(ix),b(ix),norm(A(ix,:)),p,d};end %#ok<AGROW>
  rows(end+1,:)={sc{z,1},method,H,member,min([mem;mb;ten;tv+4*ten;T;20-T]),p,d,g,~isempty(u),res,info.cost,1000*toc(tm)}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Actual D2T four-derivative rows on load/body/cable endpoint planes and cable angle, body angle order two, tension order two. HOCBF, strict feedback backstepping with exact virtual snap cancellation, high-order quadratic rectification. Full torque box, declared nu bounds; joint LP dual is pointwise not universal. Scalar virtual snap not arbitrary when S=0; no general forward invariance or DT claim.','cases',cell2table(rows,'VariableNames',{'Case','Method','H','InitialMember','MinInitial','PrimalMargin','DualUpper','DualGap','QPInput','RowResidual','CorrectionCost','Ms'}),'audit',cell2table(audit,'VariableNames',{'Case','Method','ActiveDualRow','Weight','RowDrift','RowNorm','Primal','DualUpper'}));
end

function r=direct_dt_kernel46(P,H)
% Explicit predecessor union into EXISTING proven sampled kernel. New
% direct lift provides candidates; it is not itself invariant under hold.
G=CBF_COMMON_GEOMETRY(P);c=full_design44(P,H,true);ky=2;rows=cell(0,15);bad=false;cnt=0;admitted=0;k=.35*[1 1.7 2.6 3.7 5];
for gap=[.5 2],env=env45(P,G,gap);env0=modal_env44(P,G,gap);% use identical planes for all gates, not different COM scene
 env.off=env0.off; % support computed from same normals; env.b stays fixed
 for dir=1:3,for f=[.2 .7 1.001 1.02 1.1],for kind=1:2
  d=eye(3);if kind==1,z=[f*c.R*d(:,dir)';zeros(2,3)];else,z=c.Si*[f*c.R*d(:,dir)';zeros(2,3)];end
  x=modal_init44(P,c,env,z,0,0,0);x(8:10)=[0;0;4];[mm,~]=modal_member44(x,c,P,env);initial=c.valid&&c.nuBound<=1000&&min(mm)>=0;
  [Z,hf,eta,er,ok]=inverse46(x,k,ky,P);direct=-inf;uc=[];if ok,[direct,~]=member46(x(8:10),Z,k,hf,eta,ky,P,env);[~,~,uc]=state46(x(8:10),Z,k,hf,eta,ky,P);end
  uw=modal_input44(x,c,P);if isempty(uc),uc=uw;end;u=[];frac=NaN;res=-inf;tm=tic;
  for a=[1 .5 .25 0],v=uw+a*(uc-uw);[gate,rr]=modal_candidate44(x,v,c,P,env);res=min([rr;1000-abs(v(1));1000-c.nuBound]);if gate&&res>=0,u=v;frac=a;break;end,end
  elapsed=1000*toc(tm);done=0;mn=NaN;ph=NaN;cert=~isempty(u);
  if cert
   cnt=cnt+1;admitted=admitted+~initial;mn=inf;ph=inf;
   for i=1:8
    [~,Y]=ode45(@(t,y)actual43(t,y,u,P,true),linspace(0,H,7),x,odeset('RelTol',1e-10,'AbsTol',1e-12));for l=1:size(Y,1),[p,~,~]=modal_phys44(Y(l,:)',u,c,P,env);ph=min(ph,p);end;x=Y(end,:)';mm=modal_member44(x,c,P,env);mn=min(mn,min(mm));bad=bad||mn<-1e-7||ph<-1e-7||abs(u(1))>1000+1e-7;u=modal_input44(x,c,P);done=done+1;
   end
  end
  rows(end+1,:)={H,gap,dir,f,kind,initial,direct,cert,frac,res,mn,elapsed,ph,done,c.R}; %#ok<AGROW>
 end,end,end
end
r=struct('passed',~bad&&(~c.valid||cnt>0),'scope','D2T one-hold predecessor of REV044 proven DT kernel with fixed opposing planes and ground. Direct-load CT witness only proposes inputs; terminal proof uses inherited COM certificate. Accepted predecessor union plus terminal kernel is invariant under node-aware selection; no independent direct-load DT theorem, no full-box candidate optimization. RAW DT unchanged from earlier vertical and funnel proofs.','accepted',cnt,'outsideAccepted',admitted,'cases',cell2table(rows,'VariableNames',{'H','Gap','Direction','RadiusFactor','InitialKind','InitialDTMember','DirectCTBound','AcceptedPredecessor','DirectInputFraction','GateBound','MinimumTerminalMember','SelectMs','MinimumSampledPhysical','AuditCycles','DesignRadius'}));
end

function r=cone_zero_velocity46(P,H)
% Exact finite straight-line stopping on original vertical manifold,
% not a constant-future-input collision cone assumption. B=clearance of
% finite segment [p,p+dv] (sphere distance), monotone because segment nests.
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,12);bad=false;cnt=0;M=P.m+P.mL;k=2;
for dt=[false true],for dyn=[false true]
 c=modal_design44(P,H,dt,dyn,true,2,[k k+1 k+2]);if dt,d=c.d(1);else,d=1/k;end
 if dt&&dyn,coef=[c.a(1),c.a(1)+H*c.j(1)/2,c.r(1)*c.a(1)];nu=M*abs(c.w(1))*1.5;elseif dt,coef=(c.r(1)-1)/H;nu=0;else,coef=-k;nu=M*k^3*1.5;end
 aa=max(abs(coef))*1.5;valid=all(coef<0)&&M*(P.gravity-aa)>=.05*M/P.mL&&M*(P.gravity+aa)<=20&&nu<=1000;
 for vv=[-1.5 -.5 -.05 0 .05 .5 1.5],for gap=[.05 .5 2]
  sg=sign(vv);if sg==0,sg=1;end;p=[0;0;4];co=p+[0;0;sg*(P.cableL+.55+.4+gap)];if sg<0,co=p+[0;0;-(.55+.4+gap)];end
  % union of swept cable segment and end balls. Exact vertical geometry.
  m=segment_margin46(p(3),vv,d,co(3),.4,P,G);ray=segment_margin46(p(3),vv,1e8,co(3),.4,P,G);mem=valid&&m>=0;mn=NaN;ground=NaN;stopped=NaN;
  % Also certify ground for the whole path, and positive thrust/tension.
  ground=p(3)+min(0,d*vv)-max(G.loadSafetyRadius,G.cableSafetyRadius);mem=mem&&ground>=0;
  if mem,cnt=cnt+1;mn=inf;last=m;for t=0:10,[x,~,v,~]=vertical_state45(p(3),vv,k,H,dt,dyn,t*H,P);mm=segment_margin46(x(10),v,d,co(3),.4,P,G);mn=min(mn,mm);bad=bad||mm<last-1e-8;last=mm;end;stopped=abs(v);bad=bad||mn<-1e-8;end
  rows(end+1,:)={dt,dyn,H,vv,gap,valid,m,ray,ground,mem,mn,stopped}; %#ok<AGROW>
 end,end
end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact finite-stop swept segment barrier on original vertical manifold, including zero speed and safe finite stops excluded by infinite ray. Both CT and DT RAW/D2T, exact monotone modes, physical actuator/ground bounds. Not a general 3D cone CBF; finite-stop certificate comes from common policy, not an unconstrained velocity assumption.','cases',cell2table(rows,'VariableNames',{'DT','D2T','H','Speed','Gap','ActuatorDesignOK','FiniteStopMargin','InfiniteRayMargin','GroundBound','Certified','MinNestedMargin','FinalSpeed'}));
end
function m=segment_margin46(p,v,d,o,r,P,G)
a=min(p,p+d*v);b=max(p,p+d*v);D=@(x,y)max([x-o,0,o-y]);m=min([D(a,b)-r-G.loadSafetyRadius,D(a+P.cableL,b+P.cableL)-r-G.droneSafetyRadius,D(a,b+P.cableL)-r-G.cableSafetyRadius]);
end

function r=joint_compatibility46(P,H)
% Mathematical counterexample on exact upright translating state, plus
% pointwise Farkas tests and common-witness membership via direct lift.
% At horizontal load boundary derivative authority through snap is zero.
% This explicitly falsifies the WHOLE candidate set if a member with
% outward tangent exists; no SOS verification over 19D is claimed.
rows=cell(0,11);bad=false;M=P.m+P.mL;x=[hover(P);M*P.gravity;0];x(11)=1;n=[-1;0;0];v=n'*x(11:13);m0=mixed46(x,zeros(4,1),P);a=n'*m0.p2;j=n'*m0.p3;dd=n'*m0.p4;S=zeros(1,4);for i=1:4,u=zeros(4,1);u(i)=1;mm=mixed46(x,u,P);S(i)=n'*(mm.p4-m0.p4);end;bad=bad||max(abs([a,j,dd,S]))>1e-10;
% A fourth-order HOCBF candidate: at psi3=0, h=3/lambda for constant v;
% psi3 derivative=-lambda^3 independent of all actual inputs.
for method=1:3
 for h=[.125 .25 .5 .75 1 2]
  [A,b,me]=cascade_rows46(h,v,a,j,S,dd,method);member=min(me)>=-1e-12;allout=member&&b<0&&norm(A)<1e-10;
  % For method 1 at its active boundary, row equals psi3dot.
  boundary=abs(min(me))<1e-12;refute=allout&&boundary;
  if method==1&&h==.75,bad=bad||~refute||abs(b+64)>1e-10;end
  rows(end+1,:)={method,h,v,min(me),member,norm(A),b,allout,boundary,refute,H}; %#ok<AGROW>
 end
end
r=struct('passed',~bad,'scope','Analytic mixed-degree counterexample: upright horizontal load approach, load acceleration/jerk/snap input effect zero in horizontal direction, fourth-order HOCBF at h=3/lambda is outward for every real input. Other row failures are not automatically invariant-set counterexamples unless at active boundary. Complement to direct_state_inverse common-policy subset and cascade point Farkas audit. No SOS/full-space certificate.','cases',cell2table(rows,'VariableNames',{'Method','Gap','Velocity','MembershipMin','Member','RowNorm','RowDrift','AllInputRowInfeasible','ActiveBoundary','ProvedBoundaryExit','H'}));
end

% REV047: correlated all-time direct-load certificates and independent
% exact-model local physical-chart invariant barriers (no COM coordinates).
function C=bern47(Z,k,d,p,P)
% Rows 1:3 are position, 4:18 are acceleration Taylor jets (orders 0:4).
% r=exp(-base*t), k=base*d. Sparse monomial -> Bernstein conversion.
N=max(d);C=zeros(18,N+1);C(1:3,:)=repmat(p+Z'*(1./k(:)),1,N+1);
for i=1:numel(d)
 j=d(i);w=zeros(1,N+1);w(j+1)=1/nchoosek(N,j);
 for l=j+1:N,w(l+1)=w(l)*l/(l-j);end
 C(1:3,:)=C(1:3,:)-Z(i,:)'/k(i)*w;
 for l=1:5,ix=3*l+(1:3);C(ix,:)=C(ix,:)+(-k(i))^l/factorial(l-1)*Z(i,:)'*w;end
end
C(6,:)=C(6,:)+P.gravity;
end
function [L,R]=split47(C)
N=size(C,2);L=C;R=C;L(:,1)=C(:,1);R(:,end)=C(:,end);
for i=1:N-1,C=.5*(C(:,1:end-1)+C(:,2:end));L(:,i+1)=C(:,1);R(:,N-i)=C(:,end);end
end
function [a,ok]=jet_box47(C,rlo,rhi,base,hf,eta,ky,P)
A=cell(3,1);hd=cell(3,1);for j=1:3
 A{j}=zeros(5,2);hd{j}=zeros(3,2);
 for l=1:5,w=C(3*l+j,:);A{j}(l,:)=[min(w),max(w)];end
 for l=1:3,w=(-ky)^(l-1)*eta(j)/factorial(l-1)*[rlo rhi].^(ky/base);hd{j}(l,:)=[min(w),max(w)];end
 hd{j}(1,:)=hd{j}(1,:)+hf(j);
end
ok=false;a=[];
try
 [q,N]=normal_interval41(A,5);F=cell(3,1);
 for j=1:3,q{j}=-q{j}(:,[2 1]);F{j}=(P.m+P.mL)*A{j}(1:3,:)-P.m*P.cableL*(q{j}(3:5,[2 1]).*[2;6;12]);end
 [b,T]=normal_interval41(F,3);[b2,~]=normal_interval41(i18cross(b,hd,3),3);b1=i18cross(b2,b,3);Cc={b1,b2,b};om=cell(3,1);Jom=om;
 for j=1:3,jj=mod(j,3)+1;ll=mod(j+1,3)+1;col=Cc{jj};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end;om{j}=i18dot(Cc{ll},dc,2);Jom{j}=P.J(j)*om{j};end
 gy=i18cross(om,Jom,1);tau=zeros(3,2);for j=1:3,tau(j,:)=P.J(j)*om{j}(2,:)+gy{j}(1,:);end
 a=struct('q',{q},'eta',N,'T',T,'b',{b},'tau',tau);ok=true;
catch ME
 if ~any(strcmp(ME.identifier,{'CBFMethod:IntervalSqrt','CBFMethod:IntervalDenominator'})),rethrow(ME);end
end
end
function b=segdist47(c,p,q)
d=q-p;s=0;if d'*d>0,s=min(1,max(0,d'*(c-p)/(d'*d)));end;b=norm(c-p-s*d);
end
function [m,g]=cell47(C,l,r,base,hf,eta,ky,P,env)
[a,ok]=jet_box47(C,l,r,base,hf,eta,ky,P);m=-inf;g=-inf(1,10);if ~ok,return;end
G=env.G;g(1:6)=[a.b{3}(1,1)-cosd(40),-a.q{3}(1,2)-.5,P.mL*a.eta(1,1)-.05,min(a.T(1,1),20-a.T(1,2)),1-max(abs(a.tau),[],'all'),1000-2*max(abs(a.T(3,:)))];g(7:10)=inf;
for j=1:size(env.n,2)
 n=env.n(:,j);hL=min(n'*C(1:3,:))-env.b(j);qq=i18proj(a.q,n,1);hQ=hL-P.cableL*qq(1,2);
 g(7:9)=min(g(7:9),[hL-G.loadSafetyRadius,hQ-G.droneSafetyRadius,min(hL,hQ)-G.cableSafetyRadius]);
end
% Optional true sphere checks using a swept segment with endpoint boxes.
% All interpolated cable points differ from the center segment by at most
% max(endpoint box radii). Unlike fixed normals, this permits passage.
if isfield(env,'spheres')
 Llo=min(C(1:3,:),[],2);Lhi=max(C(1:3,:),[],2);qlo=zeros(3,1);qhi=qlo;
 for i=1:3,qlo(i)=a.q{i}(1,1);qhi(i)=a.q{i}(1,2);end
 Qlo=Llo-P.cableL*qhi;Qhi=Lhi-P.cableL*qlo;lc=(Llo+Lhi)/2;qc=(Qlo+Qhi)/2;lr=norm(Lhi-Llo)/2;qr=norm(Qhi-Qlo)/2;
 for i=1:numel(env.spheres),o=env.spheres(i);c=o.center;r0=o.params.radius;g(10)=min([g(10),norm(c-lc)-lr-r0-G.loadSafetyRadius,norm(c-qc)-qr-r0-G.droneSafetyRadius,segdist47(c,lc,qc)-max(lr,qr)-r0-G.cableSafetyRadius]);end
end
m=min(g);
end
function [m,g,nleaf,depth]=cert47(p,Z,k,d,hf,eta,ky,P,env,maxdepth)
C=bern47(Z,k,d,p,P);base=k(1)/d(1);[m,g,nleaf,depth]=node47(C,0,1,base,hf,eta,ky,P,env,0,maxdepth);
end
function [m,g,nleaf,depth]=node47(C,l,r,base,hf,eta,ky,P,env,dep,limit)
[m,g]=cell47(C,l,r,base,hf,eta,ky,P,env);nleaf=1;depth=dep;
if m>=0||dep>=limit,return;end
[A,B]=split47(C);mid=(l+r)/2;
% A negative exact point suffices to reject this proposed policy (not all inputs).
[mp,~]=cell47(A(:,end),mid,mid,base,hf,eta,ky,P,env);if mp< -1e-9,m=mp;return;end
% Start at r=1 (present) and retain all leaves through r=0 (infinite future).
[m,g,nleaf,depth]=node47(B,mid,r,base,hf,eta,ky,P,env,dep+1,limit);if m<0,return;end
[m2,g2,n2,d2]=node47(A,l,mid,base,hf,eta,ky,P,env,dep+1,limit);m=min(m,m2);g=min(g,g2);nleaf=nleaf+n2;depth=max(depth,d2);
end
function [Z,hf,eta,err,ok]=lift47(x,k,ky,P,choice)
[Z,hf,eta,err,ok]=inverse46(x,k,ky,P);if ~ok||choice==0,return;end
% Select the free axial derivatives by a weighted least-squares surrogate
% of actual displacement, acceleration and higher derivatives, not mode norm.
m=mixed46(x,zeros(4,1),P);S=bsxfun(@power,-k(:)',(0:4)');D1=[zeros(3,3);m.q';3*m.qd'];D2=[zeros(4,3);m.q'];W1=S\D1;W2=S\D2;
t=linspace(0,8/min(k),25)';E=exp(-t*k(:)');F=[(1-E)./k(:)';.25*E.*k(:)';.01*E.*k(:)'.^3;.001*E.*k(:)'.^5];V=F*Z;A=F*W1;B=F*W2;w=[A(:),B(:)]\(-V(:));Z=Z+w(1)*W1+w(2)*W2;
[a,yes]=jet46(Z,k,hf,eta,ky,P,false);ok=false;if ~yes,return;end;y=state46(x(8:10),Z,k,hf,eta,ky,P,a);if y(1:4)'*x(1:4)<0,y(1:4)=-y(1:4);end;err=norm(y-x,inf);ok=err<1e-7;
end
function x=state_seed47(P,amp,dir,sp)
% Deterministic, identical physical state for all policy comparisons.
x=[hover(P);(P.m+P.mL)*P.gravity;0];x(8:10)=[0;0;4];D=directions42();x(11:13)=sp*D(:,dir);
a=amp*[.13;-.18;.09];x(1:4)=[sqrt(1-a'*a);a];x(5:7)=amp*[.2;-.3;.15];q=[amp*.25;-amp*.18;-1];q=q/norm(q);wc=amp*[.3;.15;-.1];x(14:16)=q;x(17:19)=wc-q*(q'*wc);x(20)=x(20)+.4*amp;x(21)=-.3*amp;
end
function r=direct_modal_opt47(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,20);audit=cell(0,13);bad=false;count=0;ky=2;D=directions42();
% Same fixed planes and physical states across all rates; all candidate
% choices offline, not a future-input assumption or real-time QP.
dbank={[10 17 26 37 50],[10 17 26 37 50],[1 2 3 4 5],[1 2 3 4 5],[1 2 3 4 5],[1 2 3 4 5]};base=[.035 .06 .6 1 1.5 2];
for gap=[.5 2],env=env45(P,G,gap);for amp=[0 .01 .05],for dir=1:6,for sp=[.05 .2 .5 1 1.5]
 x=state_seed47(P,amp,dir,sp);best=-inf;old=-inf;cor=-inf;which=0;ch=-1;dist=NaN;err=NaN;oe=NaN;leaves=0;tm=tic;
 for i=1:numel(base),d=dbank{i};k=base(i)*d;for choice=0:1
  t0=tic;[Z,hf,eta,e,ok]=lift47(x,k,ky,P,choice);m=-inf;g=-inf(1,10);nl=0;dep=0;oldi=NaN;dispN=NaN;
  if ok
   if i<=2&&choice==0,[oldi,~]=segmented46(x(8:10),Z,k,hf,eta,ky,P,env);old=max(old,oldi);end
   [m,g,nl,dep]=cert47(x(8:10),Z,k,d,hf,eta,ky,P,env,10);dispN=D(:,dir)'*(Z'*(1./k(:)));
   if i<=2&&choice==0,cor=max(cor,m);end
   if m>best,best=m;which=i;ch=choice;dist=dispN;err=e;leaves=nl;Zb=Z;hb=hf;eb=eta;kb=k;end
  end
  audit(end+1,:)={gap,amp,dir,sp,i,choice,e,m,oldi,dispN,nl,dep,1000*toc(t0)}; %#ok<AGROW>
 end,end
 elapsed=1000*toc(tm);yes=best>=0;sampleMin=NaN;maxLoad=NaN;maxDrone=NaN;
 if yes
  count=count+1;[pn,zn,en]=flow46(x(8:10),Zb,kb,eb,ky,H);xn=state46(pn,zn,kb,hb,en,ky,P);if xn(1:4)'*x(1:4)<0,xn(1:4)=-xn(1:4);end
  [~,Y]=ode45(@(t,y)rhs46(t,y,x(8:10),Zb,kb,hb,eb,ky,P,true),[0 H],x,odeset('RelTol',1e-10,'AbsTol',1e-12));oe=norm(Y(end,:)'-xn,inf);bad=bad||oe>1e-7;
  sampleMin=inf;maxLoad=0;maxDrone=0;for t=[0 H .1 .25 .5 1 2 4 8 16 32], [pt,zt,et]=flow46(x(8:10),Zb,kb,eb,ky,t);[xt,~,ut]=state46(pt,zt,kb,hb,et,ky,P);sampleMin=min(sampleMin,physical47(xt,ut,P,env,true));maxLoad=max(maxLoad,norm(xt(11:13)));maxDrone=max(maxDrone,norm(xt(11:13)-P.cableL*cross(xt(17:19),xt(14:16))));end;bad=bad||sampleMin<-1e-7;
 end
 % Old may certify where new subdivision is inconclusive. Keep old family.
 rows(end+1,:)={H,gap,amp,dir,sp,old,cor,best,old>=0,cor>=0,yes,which,ch,dist,err,oe,elapsed,sampleMin,maxLoad,maxDrone}; %#ok<AGROW>
end,end,end,end
r=struct('passed',~bad&&count>0,'scope','Direct-load CT RAW/D2T certified common smooth witness; correlated Bernstein hulls plus nonlinear interval jets cover r in [0,1] incl infinite future, fixed planes and ground, all physical/input bounds. Retained suffix is invariant in lifted phase space. Rate bank and weighted derivative lift are OFFLINE proposals, no global optimum, no DT or QP theorem.','cases',cell2table(rows,'VariableNames',{'H','Gap','Perturb','Direction','Speed','OldBound','SameRateCorrelatedBound','BestBound','OldCertified','SameRateCertified','Certified','RateIndex','LiftChoice','SignedFinalDisplacement','InverseError','ODEError','OfflineMs','MinSamplePhysical','MaxLoadSpeed','MaxDroneSpeed'}),'audit',cell2table(audit,'VariableNames',{'Gap','Perturb','Direction','Speed','RateIndex','LiftChoice','InverseError','Bound','OldBound','SignedFinalDisplacement','Leaves','Depth','Ms'}));
end
function r=swept_geometry47(P,H)
G=CBF_COMMON_GEOMETRY(P);rows=cell(0,10);bad=false;cnt=0;ky=2;d=1:5;
for speed=[0 .05 .2 .5 1],for side=[.85 1.15 1.5],for gain=[.6 1 1.5]
 x=state_seed47(P,0,1,speed);env=env45(P,G,2);env.n=[0;0;1];env.b=0;env.spheres=obs([.7;side;4],.25);k=gain*d;[Z,hf,eta,e,ok]=lift47(x,k,ky,P,0);m=-inf;fixed=-inf;gg=-inf(1,10);nl=0;
 if ok
  [m,gg,nl]=cert47(x(8:10),Z,k,d,hf,eta,ky,P,env,10);
  c=env.spheres.center;n=x(8:10)-c;n=n/norm(n);ef=rmfield(env,'spheres');ef.n=[ef.n,n];ef.b=[0;n'*c+.25];fixed=cert47(x(8:10),Z,k,d,hf,eta,ky,P,ef,10);
 end
 if m>=0,cnt=cnt+1;end
 rows(end+1,:)={H,speed,side,gain,e,m,fixed,m>=0,fixed>=0,nl}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','True static sphere versus whole swept load/drone spheres and cable capsule, using interval endpoint boxes and nested future policy. Ground, tilt, tension and input also hard. Fixed initial separating plane comparison, no moving obstacles, no DT claim.','cases',cell2table(rows,'VariableNames',{'H','Speed','LateralOffset','Gain','InverseError','SweptBound','FixedPlaneBound','SweptCertified','PlaneCertified','Leaves'}));
end

function [A,B]=linear47(P,dyn)
% Physical chart z=[Qvec,w,pL-p*,vL,qxy,wCxy,(T-mg,Tdot)].
n=16+2*dyn;A=zeros(n);B=zeros(n,4);M=P.m+P.mL;I=P.m*P.cableL;mg=M*P.gravity;
A(1:3,4:6)=.5*eye(3);A(7:9,10:12)=eye(3);A(10:11,13:14)=-P.gravity*eye(2);A(13:14,15:16)=[0 -1;1 0];A(15:16,1:2)=2*mg/I*eye(2);A(15:16,13:14)=mg/I*[0 -1;1 0];B(4:6,2:4)=diag(1./P.J(:));
if dyn,A(12,17)=1/M;A(17,18)=1;B(18,1)=1;else,B(12,1)=1/M;end
end
function [z,ok]=chart47(x,p,P,dyn)
if x(1)<0,x(1:4)=-x(1:4);end
z=chart(x(1:19),p);if dyn,z=[z;x(20)-(P.m+P.mL)*P.gravity;x(21)];end
ok=x(1)>0&&x(16)<0&&abs(norm(x(1:4))-1)<1e-7&&abs(norm(x(14:16))-1)<1e-7&&abs(x(14:16)'*x(17:19))<1e-7;
end
function x=unchart47(z,p,P,dyn)
x=unchart(z(1:16),p);if dyn,x=[x;(P.m+P.mL)*P.gravity+z(17);z(18)];end
end
function [c,ph]=remainder47(d,uc,R,P,dyn,env,p)
% |z_i| <= d_i*s, |delta input_i| <= uc_i*s, s<=R.
% Exact nonlinear chart drift minus A*z+B*du <= c_i*s^2.
% No local linear-model substitution for the plant.
n=numel(d);c=inf(n,1);ph=-inf(8,1);a=norm(d(1:3));w=norm(d(4:6));q=norm(d(13:14));v=norm(d(15:16));M=P.m+P.mL;I=P.m*P.cableL;mg=M*P.gravity;
if dyn,t=d(17);else,t=uc(1);end;tm=mg+t*R;tn=mg-t*R;
if max(a,q)*R>.5||tn<=0,return;end
% q_z=-sqrt(1-|qxy|^2), Q0=sqrt(1-|Qvec|^2),
% |wc_z|<=2|qxy||wcxy|, |b-e3|<=2|Qvec|.
wc=(1+2*q*R)*v;E=2*tm/M*(q+a)^2+I/M*wc^2;
c=zeros(n,1);c(1:3)=.5*(a+a*a*R)*w;c(4:6)=max(P.J)/min(P.J)*w*w;
c(10:12)=tm/M*q*q+t/M*q+E;c(13:14)=3*v*q*q*R;
c(15:16)=(tm*(q*q+3*a*a+4*q*a)+t*(q+2*a))/I;
% Pure physical bounds on the entire tube, including full cable segment.
G=env.G;pos=norm(d(7:9))*R;qd=2*q*R;pQ=p+[0;0;P.cableL];g=inf;
for j=1:size(env.n,2),n0=env.n(:,j);hl=n0'*p-env.b(j)-pos;hq=n0'*pQ-env.b(j)-pos-P.cableL*qd;g=min([g,hl-G.loadSafetyRadius,hq-G.droneSafetyRadius,min(hl,hq)-G.cableSafetyRadius]);end
ph=[1-2*(a*R)^2-cosd(40);sqrt(1-(q*R)^2)-.5;P.mL/M*tn*(1-2*(q+a)^2*R^2)-.05;tn;20-tm;1-max(uc(2:4))*R;g;inf];if dyn,ph(8)=1000-uc(1)*R;end
end
function c=local_design47(P,H,dyn,dt,env,p)
[A,B]=linear47(P,dyn);n=size(A,1);F0=expm([A B;zeros(4,n+4)]*H);Ad=F0(1:n,1:n);Bd=F0(1:n,n+1:end);Q=diag([4*ones(1,3),.5*ones(1,3),4*ones(1,3),2*ones(1,3),6*ones(1,2),ones(1,2)]);R0=diag([.2 1 1 1]);S=diag([20 1 1 1]);if dyn,Q=blkdiag(Q,diag([.1 .002]));R0(1,1)=1e-4;S(1,1)=1000;end
[K,~]=riccati(Ad,Bd,Q,R0);c=struct('valid',false,'K',K,'C',eye(n),'rad',0,'d',zeros(n,1),'uc',zeros(4,1),'rho',inf,'epsilon',0,'ph',-inf,'bound',inf,'dyn',dyn,'dt',dt,'S',S,'p',p,'lin',inf,'rem',inf,'rhoNom',inf);
if dt,F=Ad+Bd*K;if max(abs(eig(F)))>=1,return;end
 % Lyapunov equation with positive-definite Q; explicit residual check.
 if exist('dlyap','file')==2,L=dlyap(F',Q);else,L=reshape((eye(n*n)-kron(F',F'))\Q(:),n,n);end
else,F=A+B*K;if max(real(eig(F)))>=0,return;end
 if exist('lyap','file')==2,L=lyap(F',Q);else,L=reshape(-(kron(eye(n),F')+kron(F',eye(n)))\Q(:),n,n);end
end
L=(L+L')/2;[C,flag]=chol(L);if flag~=0,return;end;Ci=C\eye(n);c.C=C;d0=vecnorm(Ci,2,2);
if dt
 rho=norm(C*F*Ci,2);gain=norm(C*Bd*S,2);if rho>=1,return;end
 epsilon=(1-rho)/(4*max(gain,eps));rhoNom=rho+gain*epsilon;
else
 D=Ci'*(F'*L+L*F)*Ci;decay=-.5*max(eig((D+D')/2));gain=norm(C*B*S,2);if decay<=0,return;end
 epsilon=decay/(4*max(gain,eps));rhoNom=-decay+gain*epsilon;rho=-decay;
end
uc=vecnorm(K*Ci,2,2)+diag(S)*epsilon;c.uc=uc;c.epsilon=epsilon;c.rho=rho;c.rhoNom=rhoNom;
if dt
 E=expm([abs(A) abs(B);zeros(4,n+4)]*H);lin=E(1:n,:)*[d0;uc];
 W=expm([abs(A) eye(n);zeros(n,2*n)]*H);W=W(1:n,n+1:end);
 d=1.2*lin+1e-10; % strict tube bootstrap using componentwise comparison
else,d=d0;lin=d0;W=eye(n);end
c.d=d;c.lin=max(lin);% fixed design; radius checked for full continuum
for rad=10.^(-10:.25:1)
 [rc,ph]=remainder47(d,uc,rad,P,dyn,env,p);if any(~isfinite(rc))||min(ph)<=0,continue;end
 if dt
  tube=lin+W*rc*rad;bound=rhoNom+norm(abs(C)*W*rc)*rad;valid=all(tube<d)&&bound<1;
 else,bound=rhoNom+norm(abs(C)*rc)*rad;valid=bound<0;end
 if valid,c.valid=true;c.rad=rad;c.ph=min(ph);c.bound=bound;c.rem=norm(abs(C)*W*rc);end
end
end
function [u,s,ok,frac]=local_input47(x,c,P,nom)
[z,ok]=chart47(x,c.p,P,c.dyn);s=norm(c.C*z);ok=ok&&c.valid&&s<=c.rad;ub=c.K*z;off=zeros(4,1);if ~c.dyn,off(1)=(P.m+P.mL)*P.gravity;end;w=c.S\(nom-off-ub);frac=min(1,c.epsilon*s/max(norm(w),realmin));u=off+ub+c.S*(frac*w);
end
function dx=local_rhs47(t,x,c,P,nom)
[u,~,~,~]=local_input47(x,c,P,nom);dx=actual43(t,x,u,P,c.dyn);
end
function m=physical47(x,u,P,env,dyn)
if dyn,T=x(20);else,T=u(1);end
[~,d]=CBF_COMMON_MODEL(x(1:19),[T;u(2:4)],P);G=env.G;q=x(14:16);m=min([d.b3(3)-cosd(40),-q(3)-.5,P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(d.pTdot)^2-T*q'*d.b3)-.05,T,20-T,1-max(abs(u(2:4)))]);if dyn,m=min(m,1000-abs(u(1)));end
for j=1:size(env.n,2),n=env.n(:,j);hl=n'*d.pLoad-env.b(j);hq=n'*d.pDrone-env.b(j);m=min([m,hl-G.loadSafetyRadius,hq-G.droneSafetyRadius,min(hl,hq)-G.cableSafetyRadius]);end
end
function r=direct_sampled_kernel47(P,H)
G=CBF_COMMON_GEOMETRY(P);p=[0;0;4];rows=cell(0,17);audit=cell(0,10);bad=false;cnt=0;
for dt=[false true],for dyn=[false true],for gap=[.5 2]
 env=env45(P,G,gap);tm=tic;c=local_design47(P,H,dyn,dt,env,p);ms=1000*toc(tm);peak=NaN;minph=NaN;rt=NaN;fr=NaN;cycles=0;posR=NaN;velR=NaN;angR=NaN;
 if c.valid
  cnt=cnt+1;Ci=c.C\eye(size(c.C));posR=c.rad*norm(Ci(7:9,:),2);velR=c.rad*norm(Ci(10:12,:),2);angR=c.rad*norm(Ci(1:3,:),2);peak=0;minph=inf;rt=0;fr=0;
  for trial=1:5
   e=randn(size(c.C,1),1);e=e/norm(e);if trial==1,e(:)=0;e(10)=1;end
   x=unchart47(.95*c.rad*Ci*e,p,P,dyn);
   for j=1:16
    off=zeros(4,1);if ~dyn,off(1)=(P.m+P.mL)*P.gravity;end;nom=off+[.2*sin(j);.02;-.01;.01];t0=tic;[u,s,ok,f]=local_input47(x,c,P,nom);rt=max(rt,1000*toc(t0));fr=max(fr,f);if ~ok,bad=true;break;end
    if dt,fun=@(t,y)actual43(t,y,u,P,dyn);else,fun=@(t,y)local_rhs47(t,y,c,P,nom);end
    [~,Y]=ode45(fun,linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));ph=inf;
    for t=1:size(Y,1),yy=Y(t,:)';if dt,uu=u;else,uu=local_input47(yy,c,P,nom);end;ph=min(ph,physical47(yy,uu,P,env,dyn));end
    x=Y(end,:)';z=chart47(x,p,P,dyn);sn=norm(c.C*z);peak=max(peak,sn/c.rad);minph=min(minph,ph);cycles=cycles+1;
    if dt,lim=c.bound*s;else,lim=exp(c.bound*H)*s;end
    bad=bad||sn>lim+1e-9*c.rad+1e-12||ph<-1e-9||sn>c.rad*(1+1e-7);audit(end+1,:)={dt,dyn,gap,trial,j,s,sn,lim,ph,f}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={dt,dyn,H,gap,c.valid,c.rad,c.rho,c.bound,c.ph,posR,velR,angR,peak,minph,cycles,rt,ms}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt==8,'scope','Independent full physical-chart local controlled invariant ellipsoid, CT and actual ZOH RAW / quadratic-thrust D2T. Exact nonlinear remainder and componentwise interval hold bootstrap; all geometry fixed opposing planes + ground, pure angles, tension and input. Common stabilizing witness plus certified nominal correction ball. Local near upright, all 3 torques, real arithmetic only. Not a COM kernel, not general 3D coverage or WCET.','cases',cell2table(rows,'VariableNames',{'DT','D2T','H','Gap','Certified','MetricRadius','NominalRateOrRho','CertifiedRateOrRho','PhysicalBound','PositionOuterRadius','VelocityOuterRadius','QuaternionOuterRadius','MaxEndpointRatio','MinSamplePhysical','Cycles','MaxSelectMs','DesignMs'}),'audit',cell2table(audit,'VariableNames',{'DT','D2T','Gap','Trial','Step','StartMetric','EndMetric','PredictedUpper','Physical','NominalFraction'}));
end

function [yes,post,phys]=pre47(x,u,c,P,H,env)
% Direct physical-state predecessor: arbitrary held input candidate, not
% assumed equal to future holds. Certified end into independent local core.
[z,ok]=chart47(x,c.p,P,c.dyn);yes=false;post=-inf;phys=-inf;if ~ok||~c.valid,return;end
[A,B]=linear47(P,c.dyn);n=numel(z);du=u;if ~c.dyn,du(1)=du(1)-(P.m+P.mL)*P.gravity;end
E=expm([abs(A) abs(B);zeros(4,n+4)]*H);lin=E(1:n,:)*[abs(z);abs(du)];d=1.5*lin+1e-12;
W=expm([abs(A) eye(n);zeros(n,2*n)]*H);W=W(1:n,n+1:end);[rc,ph]=remainder47(d,abs(du),1,P,c.dyn,env,c.p);phys=min(ph);if any(~isfinite(rc))||phys<0||any(lin+W*rc>=d),return;end
F=expm([A B;zeros(4,n+4)]*H);center=F(1:n,:)*[z;du];post=c.rad-norm(c.C*center)-norm(abs(c.C)*W*rc);yes=post>=0;
end
function r=direct_predecessor47(P,H)
G=CBF_COMMON_GEOMETRY(P);p=[0;0;4];env=env45(P,G,.5);rows=cell(0,12);bad=false;cnt=0;outside=0;
for dyn=[false true]
 c=local_design47(P,H,dyn,true,env,p);if ~c.valid,continue;end;Ci=c.C\eye(size(c.C));
 for j=1:8,for f=[.8 1 1.001 1.01 1.05]
  e=zeros(size(Ci,1),1);e(j)=1;z=f*c.rad*Ci*e;x=unchart47(z,p,P,dyn);off=zeros(4,1);if ~dyn,off(1)=(P.m+P.mL)*P.gravity;end;u=off+c.K*z;tm=tic;[yes,post,ph]=pre47(x,u,c,P,H,env);ms=1000*toc(tm);ep=NaN;ps=NaN;done=0;
  if yes
   cnt=cnt+1;outside=outside+(f>1);ps=inf;
   for t=1:8
    [~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));for l=1:size(Y,1),ps=min(ps,physical47(Y(l,:)',u,P,env,dyn));end;x=Y(end,:)';zn=chart47(x,p,P,dyn);ep=norm(c.C*zn)/c.rad;bad=bad||ep>1+1e-7||ps<-1e-9;[u,~,ok]=local_input47(x,c,P,off);bad=bad||~ok;done=done+1;if ~ok,break;end
   end
  end
  rows(end+1,:)={dyn,H,j,f,c.valid,yes,post,ph,ep,ps,done,ms}; %#ok<AGROW>
 end,end
end
r=struct('passed',~bad&&cnt>0,'scope','Independent direct chart DT RAW/D2T one-hold predecessor of REV047 local core, exact-model tube bootstrap and signed linear endpoint plus quadratic residual. Outside admissions only if proved; no large-domain or complete search claim.','accepted',cnt,'outsideAccepted',outside,'cases',cell2table(rows,'VariableNames',{'D2T','H','Direction','RadiusFactor','CoreValid','Certified','PostMargin','PhysicalBound','FinalRatio','MinSamplePhysical','Cycles','GateMs'}));
end
function [B,A,b,E]=backstep47(h,v,a,j,S,d,ref)
% Dimensionless strict feedback position error, equilibrium at h=ref>0.
% Scale length by ref and time by t0. Four error layers; on a scalar
% free-snap chain a virtual input cancels adjacent cross terms exactly.
t0=1;k=2;y=[(h-ref)/ref;t0*v/ref;t0^2*a/ref;t0^3*j/ref];L=[1 0 0 0;k 1 0 0;1+k*k 2*k 1 0;2*k+k^3 2+3*k*k 3*k 1];E=L*y;B=1-E'*E;dr=L*[y(2:4);t0^4*d/ref];A=-2*E(4)*t0^3/ref*S;b=-2*E'*dr/t0+4*B;
end
function r=equilibrium_barrier47(P,H)
% Compare corrected dimensionally consistent equilibrium backstepping with
% old biased barrier, on all actual body/load/cable planes. Point tests
% not a whole-set proof; include actual boundary counterexamples.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.planeMode='CLOSEST';sc=cases42(P);mg=(P.m+P.mL)*P.gravity;lp=optimoptions('linprog','Display','none');qp=optimoptions('quadprog','Display','none','ConstraintTolerance',1e-10);rows=cell(0,10);bad=false;I=P.m*P.cableL;M=P.m+P.mL;ell=I/M;
for z=1:size(sc,1)
 x=sc{z,2};pl=com_planes40(x,P,G,sc{z,4},o);[h,v,Ar,br]=directional_data41(x,P,H,pl);T=mg;if strcmp(sc{z,1},'zero_thrust'),T=0;end;y=[x;T;0];m=mixed46(y,zeros(4,1),P);N=numel(pl);aa=zeros(N+1,1);jj=aa;dd=aa;S=zeros(N+1,4);
 for t=1:N,s=pl(t).offset-ell;n=pl(t).n;aa(t)=n'*(m.p2+s*m.qdd);jj(t)=n'*(m.p3+s*m.q3);dd(t)=n'*(m.p4+s*m.q4);end
 aa(end)=-m.qdd(3);jj(end)=-m.q3(3);dd(end)=-m.q4(3);
 for i=1:4,u=zeros(4,1);u(i)=1;m1=mixed46(y,u,P);for t=1:N,s=pl(t).offset-ell;S(t,i)=pl(t).n'*(m1.p4+s*m1.q4)-dd(t);end;S(end,i)=-m1.q4(3)-dd(end);end
 ids=[1:N,N+2];hh=h(ids);vv=v(ids);xr=hover(P);xr(8:10)=x(8:10);hr=directional_data41(xr,P,H,pl);hr=hr(ids);valid=all(hr>0);
 [A,b,mem]=cascade_rows46(hh,vv,aa,jj,S,dd,2);old=min(mem);new=-inf;dual=NaN;pr=NaN;res=NaN;yes=false;tm=tic;
 if valid
  Bs=zeros(N+1,1);for j=1:N+1,[Bs(j),A(j,:),b(j)]=backstep47(hh(j),vv(j),aa(j),jj(j),S(j,:),dd(j),hr(j));end
  [mb,AB,bB]=rows45(h(end-1),v(end-1),Ar(end-1,:),br(end-1),.5,1);ten=-P.mL*m.g-.05;tv=-P.mL*m.gd;at=zeros(1,4);for i=1:4,u=zeros(4,1);u(i)=1;m1=mixed46(y,u,P);at(i)=-P.mL*(m1.gdd-m.gdd);end
  A=[A;AB;at];b=[b;bB;-P.mL*m.gdd+8*tv+16*ten];new=min([hh;Bs;mb;ten;tv+4*ten;T;20-T]);lo=[max(-1000,-2*T/H^2);-1;-1;-1];hi=[min(1000,2*(20-T)/H^2);1;1;1];
  [pr,dual]=review_dual38(A,b,lo,hi,lp);[u,~]=repair43(A,b,lo,hi,[0;sc{z,3}(2:4)],max(1,max(abs(lo),abs(hi))),qp,lp);yes=~isempty(u);if yes,res=min(A*u+b);bad=bad||res<-1e-6;end
 end
 rows(end+1,:)={sc{z,1},H,valid,old,new,new>=0,pr,dual,yes,1000*toc(tm)}; %#ok<AGROW>
end
% Exact scalar identity and the known high-order load boundary counterexamples.
for i=1:1000,y=randn(4,1);k=2;L=[1 0 0 0;k 1 0 0;1+k*k 2*k 1 0;2*k+k^3 2+3*k*k 3*k 1];e=L*y;u=-3*k*y(4)-(2+3*k*k)*y(3)-(2*k+k^3)*y(2)-e(3)-k*e(4);v=2*e'*L*[y(2:4);u];bad=bad||abs(v+2*k*(e'*e))>1e-8;end
r=struct('passed',~bad,'scope','Equilibrium-centered four-layer scalar backstepping uses dimensionless position and derivative errors. Exact virtual chain identity; real D2T per-part snap and body/tension point rows plus full-box dual. Rank loss still prevents global guarantee. Local physical-chart kernel separately proves common safety without arbitrary snap. Reference is fixed for each replay, not reselected during flight.','cases',cell2table(rows,'VariableNames',{'Case','H','ReferencePhysical','OldMin','NewMin','InitialMember','Primal','DualUpper','QPInput','Ms'}));
end
function r=high_order_boundary47(P,H)
% Explicit high-order rectified boundary at upright horizontal approach.
x=[hover(P);(P.m+P.mL)*P.gravity;0];x(11)=1;n=[-1;0;0];m=mixed46(x,zeros(4,1),P);S=zeros(1,4);for i=1:4,u=zeros(4,1);u(i)=1;m1=mixed46(x,u,P);S(i)=n'*(m1.p4-m.p4);end
h=(6145-sqrt(12289))/8192;[A,b,mem]=cascade_rows46(h,-1,0,0,S,0,3);[A1,b1,mem1]=cascade_rows46(.75,-1,0,0,S,0,1);B0=min(mem);B1=min(mem1);bad=abs(B0)>1e-9||abs(B1)>1e-9||norm(A)>1e-9||norm(A1)>1e-9||b>=0||b1>=0;
r=struct('passed',~bad,'scope','Exact horizontal load boundary counterexamples for REV046 fourth-order HOCBF and high-order Rectified candidate. Negative derivative independent of actual input, not proof of collision inevitability.','cases',table([1;3],[.75;h],[B1;B0],[b1;b],[norm(A1);norm(A)],'VariableNames',{'Method','Gap','Membership','BoundaryDerivative','InputRowNorm'}));
end

function r=held_braking_capture47(P,H)
% Practical-speed DT RAW attempt in ONE fixed multi-obstacle environment.
% Reuse the previously verified full-state signed feedback funnel compiler,
% with an independently selected flat finite-duration braking proposal.
% Terminal proof is the inherited physical hover chart, not COM dynamics.
G=CBF_COMMON_GEOMETRY(P);o=opts();o.geometryMode=1;o.planeMode='CLOSEST';o.margin=1e-7;o.substeps=24;none=struct([]);p0=[0;0;4];parts=[obs([3.4;0;4],.4),obs([-2.5;0;4],.4),obs([0;3.4;5],.4)];
c=orbit_funnel32(p0,1,0,P,H,none,o,G);b=orbit_block33(c,p0,1,0,P,H,none,o,G);cc=improved_local_set(P,H,p0);D=directions42();rows=cell(0,15);audit=cell(0,8);bad=false;cnt=0;
for caseid=1:4
 ds=[1 1 1 2];ss=[.2 .5 1 .5];dir=ds(caseid);sp=ss(caseid);d=D(:,dir);[x,U,tf,~,ok]=flat_proposal42(d,sp,P,H,G);status='NO_CT_PROPOSAL';cert=false;ratio=inf;domain=NaN;prad=NaN;vrad=NaN;phys=NaN;maxms=NaN;frac=NaN;steps=0;shootms=0;compilems=0;
 if ok
  N=size(U,2);[Z,F]=plan_linear_map18(cc,N);Fi=pinv(F);S=[20;1;1;1];lo=[0;-1;-1;-1];hi=[20;1;1;1];tm=tic;nt=false;
  for it=1:12
   [xf,numOK]=flow_plan18(x,U,P,H);if ~numOK,break;end
   [nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);if nt&&ratio<.1,break;end
   delta=Fi*(-Z*chart(xf,x(8:10)));U=min(hi,max(lo,U+S.*reshape(delta,4,N)));
  end
  [xf,numOK]=flow_plan18(x,U,P,H);if numOK,[nt,ratio]=capture_terminal34(xf,zeros(6,1),c,b,P,G,parts,o,[]);end;shootms=1000*toc(tm);status='NUMERIC_TERMINAL_REJECT';
  if nt
   tm=tic;cache=feedback_nominal36(x,U,P,H,parts,o);status='NOMINAL_HOLD_REJECT';
   if cache.valid
    for dom=[.0001 .0005 .001]
     [a,status]=feedback_compile35(x,U,P,H,parts,o,c,b,dom,5*dom,cache);if a.valid,cert=true;domain=dom;break;end
    end
   end
   compilems=1000*toc(tm);
  end
  if cert
   cnt=cnt+1;Ci=a.C(:,:,1)\eye(19);prad=a.r(1)*norm(Ci(8:10,:),2);vrad=a.r(1)*norm(Ci(11:13,:),2);phys=a.phys;maxms=0;frac=0;xx=x;
   for j=1:N+8
    tm=tic;
    if j<=N,[u,al,yes,~]=feedback_select36(a,j,xx,a.U(:,j)+[.1;.02;-.01;0]);else,[z,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);[u,up,al]=orbit_block_filter33(z,c.u0,c,b);yes=ck&&up<=b.R;end
    rt=1000*toc(tm);maxms=max(maxms,rt);frac=max(frac,al);if ~yes,bad=true;break;end
    [~,Y]=ode45(@(~,y)CBF_COMMON_MODEL(y,u,P),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));gmin=inf;
    for t=1:size(Y,1),yy=Y(t,:)';pl=makeplanes(yy,P,G,parts,o);gmin=min(gmin,min(gaps(yy,zeros(6,1),u,P,G,pl,o)));end
    xx=Y(end,:)';if j<=N,ep=norm(a.C(:,:,j+1)*(xx-a.X(:,j+1)))/a.r(j+1);else,[z,ck]=orbit_chart32(orbit_rot32(xx,a.pr-c.x0(8:10),0),c);ep=norm(c.C*z)/b.R;bad=bad||~ck;end
    steps=steps+1;bad=bad||ep>1+1e-6||gmin<-1e-7;audit(end+1,:)={caseid,dir,sp,j,ep,gmin,rt,al}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={dir,sp,H,tf,cert,status,ratio,domain,prad,vrad,phys,frac,steps,maxms,shootms+compilems}; %#ok<AGROW>
end
r=struct('passed',~bad&&cnt>0,'scope','Fixed environment DT RAW practical-speed capture attempt: smooth load flatness proposal, actual ZOH shooting, robust 19-state signed interval feedback funnel and inherited physical hover terminal core. All 3 obstacles, ground, physical angle/tension and input hard constraints. No D2T funnel claim; failure is not physical impossibility; offline compilation not online.' ,'admitted',cnt,'cases',cell2table(rows,'VariableNames',{'Direction','Speed','H','Duration','Certified','Status','TerminalRatio','Domain','PositionOuterRadius','VelocityOuterRadius','PhysicalBound','MaxNominalFraction','AuditSteps','MaxOnlineMs','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Case','Direction','Speed','Step','EndpointRatio','SamplePhysical','OnlineMs','NominalFraction'}));
end


% ========================== REV048 ==========================
% Non-stopping whole-system avoidance. Exact load flat-output maneuver,
% moving terminal core, and independent RAW/D2T held-input funnel proof.
function B=elevate48(B,N)
while size(B,2)<N+1
 n=size(B,2)-1; C=zeros(size(B,1),n+2); C(:,1)=B(:,1);C(:,end)=B(:,end);
 for j=1:n,C(:,j+1)=j/(n+1)*B(:,j)+(1-j/(n+1))*B(:,j+1);end
 B=C;
end
end
function [C,V]=path48(p,w,d,amp,Tf,P)
% p(s)=p+w*Tf*s+amp*d*(4*s*(1-s))^6. Zero derivatives 1..5
% of the offset at both ends; exact moving hover entry and exit.
N=12;B=p+w*Tf*(0:N)/N;B(:,7)=B(:,7)+amp*d*4^6/nchoosek(12,6);C=zeros(18,13);C(1:3,:)=B;
for j=1:6
 B=(N-j+1)/Tf*diff(B,1,2);
 if j==1,V=elevate48(B,N);else,C(3*(j-1)+(1:3),:)=elevate48(B/factorial(j-2),N);end
end
C(6,:)=C(6,:)+P.gravity;
end
function x=eval48(C,s)
while size(C,2)>1,C=(1-s)*C(:,1:end-1)+s*C(:,2:end);end;x=C;
end
function [x,u,ud]=point48(C,V,s,P)
% Point flat reconstruction using the same normalized Taylor jets as 47.
z=eval48(C,s);vv=eval48(V,s);A=cell(3,1);hd=cell(3,1);
for j=1:3,A{j}=repmat(z(3+j:3:15+j),1,2);hd{j}=zeros(3,2);end;hd{1}(1,:)=1;
[q,N]=normal_interval41(A,5);F=cell(3,1);
for j=1:3,q{j}=-q{j}(:,[2 1]);F{j}=(P.m+P.mL)*A{j}(1:3,:)-P.m*P.cableL*(q{j}(3:5,[2 1]).*[2;6;12]);end
[b,T]=normal_interval41(F,3);[b2,~]=normal_interval41(i18cross(b,hd,3),3);b1=i18cross(b2,b,3);Cc={b1,b2,b};om=cell(3,1);Jom=om;
for j=1:3,jj=mod(j,3)+1;ll=mod(j+1,3)+1;col=Cc{jj};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end;om{j}=i18dot(Cc{ll},dc,2);Jom{j}=P.J(j)*om{j};end
gy=i18cross(om,Jom,1);tau=zeros(3,2);for j=1:3,tau(j,:)=P.J(j)*om{j}(2,:)+gy{j}(1,:);end
a=struct('q',{q},'eta',N,'T',T,'b',{b},'cols',{Cc},'omega',{om},'tau',tau);
[x,u,ud]=state46(z(1:3),vv',1,[1;0;0],zeros(3,1),1,P,a);
end
function [m,g,n]=cert_path48(C,P,env,dep)
[m,g]=cell47(C,0,1,1,[1;0;0],zeros(3,1),1,P,env);n=1;
if m>=0||dep<=0,return;end
[A,B]=split47(C);mp=cell47(A(:,end),0,0,1,[1;0;0],zeros(3,1),1,P,env);if mp<-1e-9,m=mp;return;end
[m,g,n]=cert_path48(A,P,env,dep-1);if m<0,return;end
[m2,g2,n2]=cert_path48(B,P,env,dep-1);m=min(m,m2);g=min(g,g2);n=n+n2;
end
function [env,p,w,d,amp,Tf]=scene48(P,H,scene,route,sp)
G=CBF_COMMON_GEOMETRY(P);p=[0;0;4];w=[sp;0;0];Tf=ceil(8/sp/H)*H;
D=[0 0 0 0;1 -1 0 0;0 0 1 -1];d=D(:,route);amp=1.7;if route>=3,amp=3.1;end
% One common obstruction at the load, cable and drone height respectively.
% Scene 4: all three, plus lateral obstruction; not moved with speed/route.
if scene==1,parts=obs([4;0;4],.35);elseif scene==2,parts=obs([4;0;5],.35);elseif scene==3,parts=obs([4;0;6],.35);else,parts=[obs([4;0;4],.35),obs([4;0;5],.35),obs([4;0;6],.35),obs([4;2.8;5],.35)];end
env=struct('G',G,'n',[0;0;1],'b',0,'spheres',parts);
end
function [e,pf]=terminal48(env,p,w,Tf)
% All finite obstacle spheres lie behind a common forward plane. Ground
% is invariant under horizontal Galilean translation. Future plane rates >=0.
pf=p+w*Tf;n=w/norm(w);b=-inf;
for j=1:numel(env.spheres),o=env.spheres(j);b=max(b,n'*o.center+o.params.radius);end
e=struct('G',env.G,'n',[[0;0;1],n],'b',[0;b]);
end
function m=geom48(p,q,rp,rq,P,env)
G=env.G;pQ=p-P.cableL*q;rr=rp+P.cableL*rq;m=min([p(3)-rp-G.loadSafetyRadius,pQ(3)-rr-G.droneSafetyRadius,min(p(3)-rp,pQ(3)-rr)-G.cableSafetyRadius]);
for j=1:numel(env.spheres),o=env.spheres(j);c=o.center;R=o.params.radius;m=min([m,norm(c-p)-rp-R-G.loadSafetyRadius,norm(c-pQ)-rr-R-G.droneSafetyRadius,segdist47(c,p,pQ)-max(rp,rr)-R-G.cableSafetyRadius]);end
end
function m=phys48(x,rad,Tr,tau,ur,P,env,shift,shiftR)
% Separate whole-body geometry and hard angular/tension/input bounds.
[~,a]=CBF_COMMON_MODEL(x(1:19),[mean(Tr);tau],P);q=x(14:16);w=x(17:19);dqdot=rad(6)+norm(w)*rad(5);qu=q'*a.b3+rad(5)+2*rad(1);ten=P.mL/(P.m+P.mL)*(P.m*P.cableL*max(0,norm(a.pTdot)-dqdot)^2-max(Tr*qu))-.05;
m=min([geom48(x(8:10)+shift,q,rad(3)+shiftR,rad(5),P,env),a.b3(3)-2*rad(1)-cosd(40),-q(3)-rad(5)-.5,ten,Tr(1),20-Tr(2),1-max(abs(tau)+ur)]);
end
function r=swept_avoidance48(P,H)
rows=cell(0,19);audit=cell(0,10);bad=false;cnt=0;
for sc=1:4,for route=1:4,for sp=[.5 1 1.5]
 [env,p,w,d,amp,Tf]=scene48(P,H,sc,route,sp);[C,V]=path48(p,w,d,amp,Tf,P);tm=tic;[m,g,n]=cert_path48(C,P,env,12);elapsed=1000*toc(tm);[et,pf]=terminal48(env,p,w,Tf);tail=min(et.n'*pf-et.b-max([env.G.loadSafetyRadius,env.G.droneSafetyRadius,env.G.cableSafetyRadius]));yes=m>=0&&tail>0;err=NaN;rejoin=NaN;fwd=NaN;sample=NaN;maxTilt=NaN;maxSwing=NaN;
 if yes
  cnt=cnt+1;[x0,~,~]=point48(C,V,0,P);[xe,~,~]=point48(C,V,1,P);ref=[hover(P);(P.m+P.mL)*P.gravity;0];ref(8:10)=pf;ref(11:13)=w;rejoin=norm(xe-ref,inf);err=0;sample=inf;fwd=inf;maxTilt=0;maxSwing=0;
  for j=0:20,s=j/20;[x,u,ud]=point48(C,V,s,P);fwd=min(fwd,w'*x(11:13)/norm(w));sample=min(sample,phys48(x,zeros(6,1),[u(1),u(1)],u(2:4),zeros(3,1),P,env,zeros(3,1),0));
   % Use actual axis component, not Euler angles.
   R=rot44(x(1:4));maxTilt=max(maxTilt,acosd(max(-1,min(1,R(3,3)))));maxSwing=max(maxSwing,acosd(max(-1,min(1,-x(16)))));
  end
  for dyn=[false true]
   for s=[0 .24 .49 .74 .96]
    [x,~,~]=point48(C,V,s,P);if ~dyn,x=x(1:19);end;hh=min(H,(1-s)*Tf);
    [~,Y]=ode45(@(t,y)rhs_path48(t,y,C,V,s*Tf,Tf,P,dyn),[0 hh],x,odeset('RelTol',1e-10,'AbsTol',1e-12));xn=point48(C,V,s+hh/Tf,P);if ~dyn,xn=xn(1:19);end;if xn(1:4)'*Y(end,1:4)'<0,xn(1:4)=-xn(1:4);end;e0=norm(Y(end,:)'-xn,inf);err=max(err,e0);audit(end+1,:)={sc,route,sp,dyn,s,hh,e0,sample,fwd,rejoin}; %#ok<AGROW>
   end
  end
  bad=bad||err>1e-7||rejoin>1e-7||sample<-1e-7||fwd<sp-1e-8;
 end
 rows(end+1,:)={sc,route,sp,Tf,amp,yes,m,tail,n,elapsed,err,rejoin,fwd,sample,maxTilt,maxSwing,g(4),g(5),g(10)}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Finite smooth non-stopping direct load maneuver, fixed forward speed, exact CT RAW/D2T flat reconstruction and full Bernstein/interval whole-system certificate, then exact horizontal moving hover in clear ray. No fixed-plane restriction during maneuver; retained phase witness, not a general CT CBF-QP. No directed rounding.','cases',cell2table(rows,'VariableNames',{'Scene','Route','Speed','Duration','Offset','Certified','PathBound','RayBound','Leaves','OfflineMs','MaxODEError','RejoinError','MinForwardSpeed','MinSamplePhysical','MaxTiltDeg','MaxCableDeg','ThrustBound','TorqueBound','SphereBound'}),'audit',cell2table(audit,'VariableNames',{'Scene','Route','Speed','D2T','Phase','Hold','ODEError','SamplePhysical','ForwardSpeed','RejoinError'}));
end
function dx=rhs_path48(t,x,C,V,t0,Tf,P,dyn)
[~,u,ud]=point48(C,V,min(1,(t0+t)/Tf),P);if dyn,u=ud;end;dx=actual43(t,x,u,P,dyn);
end
function r=moving_terminal_kernel48(P,H)
% Galilean transform of REV047 exact local ellipsoid, fixed outward planes.
rows=cell(0,12);audit=cell(0,9);bad=false;cnt=0;mg=(P.m+P.mL)*P.gravity;
for dt=[false true],for dyn=[false true],for sp=[.5 1 1.5]
 [env,p,w,~,~,Tf]=scene48(P,H,4,1,sp);[et,pf]=terminal48(env,p,w,Tf);c=local_design47(P,H,dyn,dt,et,pf);rat=NaN;ph=NaN;ms=NaN;frac=NaN;cycles=0;vr=NaN;
 if c.valid
  cnt=cnt+1;Ci=c.C\eye(size(c.C));vr=c.rad*norm(c.d(10:12));bad=bad||vr>=sp;z=.8*c.rad*Ci(:,10);x=unchart47(z,pf,P,dyn);x(11:13)=x(11:13)+w;rat=0;ph=inf;ms=0;frac=0;
  for j=1:16
   t0=(j-1)*H;y=relative48(x,w,t0);off=zeros(4,1);if ~dyn,off(1)=mg;end;nom=off+[.1*sin(j);.01;-.01;0];tt=tic;[u,s,ok,f]=local_input47(y,c,P,nom);ms=max(ms,1000*toc(tt));frac=max(frac,f);if ~ok,bad=true;break;end
   if dt,fun=@(t,z)actual43(t,z,u,P,dyn);else,fun=@(t,z)moving_rhs48(t,z,w,t0,c,P,nom);end
   [~,Y]=ode45(fun,linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
   for l=1:size(Y,1),xx=Y(l,:)';if dt,uu=u;else,uu=local_input47(relative48(xx,w,t0+(l-1)*H/4),c,P,nom);end;T=uu(1);if dyn,T=xx(20);end;ph=min(ph,phys48(xx,zeros(6,1),[T T],uu(2:4),zeros(3,1),P,env,zeros(3,1),0));end
   x=Y(end,:)';zz=chart47(relative48(x,w,j*H),pf,P,dyn);sn=norm(c.C*zz);rat=max(rat,sn/c.rad);if dt,upper=c.bound*s;else,upper=exp(c.bound*H)*s;end;bad=bad||sn>upper+1e-10||ph<-1e-8;cycles=cycles+1;audit(end+1,:)={dt,dyn,sp,j,s,sn,upper,ph,w'*x(11:13)/sp}; %#ok<AGROW>
  end
 end
 rows(end+1,:)={dt,dyn,sp,c.valid,c.rad,c.bound,c.ph,rat,ph,vr,frac,ms}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt==12,'scope','Moving terminal ellipsoid, exact horizontal Galilean symmetry, all fixed plane rates nonnegative, same original CT/DT RAW/D2T dynamics and certified nominal correction ball. Positive forward velocity if velocity outer radius smaller than reference speed. Tiny local set, not whole avoidance corridor.','cases',cell2table(rows,'VariableNames',{'DT','D2T','Speed','Certified','MetricRadius','RateOrRho','PhysicalBound','MaxRatio','MinPhysical','VelocityOuterRadius','MaxNominalFraction','MaxSelectMs'}),'audit',cell2table(audit,'VariableNames',{'DT','D2T','Speed','Step','Start','End','Upper','Physical','ForwardSpeed'}));
end
function y=relative48(x,w,t)
y=x;y(8:10)=x(8:10)-w*t;y(11:13)=x(11:13)-w;
end
function dx=moving_rhs48(t,x,w,t0,c,P,nom)
u=local_input47(relative48(x,w,t0+t),c,P,nom);dx=actual43(t,x,u,P,c.dyn);
end
function [Tr,Tdr,T0,Td0]=thrust48(x,u,dyn,a,b)
if ~dyn,Tr=[u(1) u(1)];Tdr=[0 0];T0=u(1);Td0=0;return;end
T0=x(20)+a*x(21)+.5*a*a*u(1);Td0=x(21)+a*u(1);t=[a b];if u(1)~=0,z=-x(21)/u(1);if z>a&&z<b,t(end+1)=z;end,end
v=x(20)+x(21)*t+.5*u(1)*t.^2;Tr=[min(v) max(v)];Tdr=sort(x(21)+u(1)*[a b]);
end
function [tr,ok]=tube48(x,u,P,H,dyn,ns)
% Nominal Taylor enclosure for exact RAW or D2T with full yaw torque.
% T,Tdot exact polynomial. Six physical block radii; local error included
% at every substep, including projection back to unit/tangent manifold.
tr=struct('X',zeros(19,ns),'R',zeros(6,ns),'T',zeros(ns,2),'Td',zeros(ns,2),'endState',x,'loc',zeros(numel(x),1));ok=false;z=x(1:19);r=zeros(6,1);h=H/ns;
for j=1:ns
 a=(j-1)*h;[Tr,Tdr,T0,Td0]=thrust48(x,u,dyn,a,a+h);if Tr(1)<0||Tr(2)>20,return;end
 ur=[T0;u(2:4)];dT=max(abs(Tr-T0));df=[0;0;0;dT/(P.m+P.mL);0;dT/(P.m*P.cableL)];v=blocknorm(CBF_COMMON_MODEL(z,ur,P));rr=r+h*(v+df)+1e-13;
 for it=1:20
  need=r+h*(v+df+variation(z,ur,P,rr))+1e-13;if all(rr>=need),break;end;rr=1.05*max(rr,need)+1e-13;
 end
 if any(~isfinite(rr))||max(rr)>1e3||any(rr<need),return;end
 tr.X(:,j)=z;tr.R(:,j)=rr;tr.T(j,:)=Tr;tr.Td(j,:)=Tdr;
 nu=0;if dyn,nu=u(1);end;w=[nu;u(2:3)];J0=i18jet(z,zeros(6,1),[T0 T0],[Td0 Td0],w,P,u(4));J4=i18jet(z,rr,Tr,Tdr,w,P,u(4));zn=zeros(19,1);e=zn;
 for l=1:19,cc=mean(J0{l},2);zn(l)=cc'*(h.^(0:4))';e(l)=max(abs(J4{l}(5,:)-cc(5)))*h^4;end
 if any(~isfinite(zn))||min(norm(zn(1:4)),norm(zn(14:16)))<1e-10,return;end
 A=comparison19(z,rr,[Tr(2);u(2:4)],P);r=expm(A*h)*r+blocknorm(e);zz=physical_center35(zn);r=r+blocknorm(zz-zn);z=zz;
end
tr.endState=z;tr.loc=repelem(r,[4;3;3;3;3;3]);if dyn,tr.endState=[z;x(20)+H*x(21)+.5*H^2*u(1);x(21)+H*u(1)];tr.loc=[tr.loc;0;0];end;ok=true;
end
function [L,U]=aug_jac48(z,r,T,Tr,tau,cap,P,dyn)
% Interval Jacobian of polynomial extension of augmented difference ODE
% [delta x;delta u], delta u'=0. For D2T, thrust is a STATE, not held.
[A,B]=jac_interval35(z,r,[T;tau],[max(abs(Tr-T));cap(2:4)],P);
if ~dyn,L=A;U=B;return;end
L=zeros(25);U=L;L(1:19,1:20)=A(1:19,1:20);U(1:19,1:20)=B(1:19,1:20);L(1:19,23:25)=A(1:19,21:23);U(1:19,23:25)=B(1:19,21:23);L(20,21)=1;U(20,21)=1;L(21,22)=1;U(21,22)=1;
end
function [F,E,pm,ok,minv]=map48(tr,x,u,P,H,dyn,dom,cap,env,w,t0)
% Uniform state/input domain, entire hold. Bound perturbation by physical
% block comparison (time-varying thrust perturbation allowed); then signed
% interval variational map on enclosing convex boxes, not on samples.
n=numel(x);F=eye(n+4);E=zeros(n+4);pm=inf;minv=inf;ok=false;ns=size(tr.X,2);h=H/ns;
if dyn,dT=dom*(1+H)+.5*H^2*cap(1);else,dT=cap(1);end
if min(tr.T(:,1))-dT<0||max(tr.T(:,2))+dT>20,return;end
[Ep,Gp]=compare_input20(x(1:19),P,H,dom);dr=Ep*(dom*ones(6,1))+Gp*[dT;cap(2:4)];
for j=1:ns
 r=tr.R(:,j)+dr;z=tr.X(:,j);Tr=tr.T(j,:)+[-dT dT];T=mean(tr.T(j,:));shift=w*(t0+(j-1)*h);pm=min(pm,phys48(z,r,Tr,u(2:4),cap(2:4),P,env,shift,norm(w)*h));minv=min(minv,w'*(z(11:13)+w)/norm(w)-r(4));if pm<=1e-8||minv<=0,return;end
 [lo,hi]=aug_jac48(z,r,T,Tr,u(2:4),cap,P,dyn);A=(lo+hi)/2;D=max(abs(hi-A),abs(lo-A));Z=abs(A);nn=n+4;B=expm([Z+D D;zeros(nn) Z]*h);W=max(0,B(1:nn,nn+1:end));K=expm(A*h);E=abs(K)*E+W*(abs(F)+E);F=K*F;
end
F=F(1:n,:);E=E(1:n,:);ok=all(isfinite([F(:);E(:)]));
end
function [U,x,ratio,it,ok]=shoot48(C,V,Tf,w,P,H,dyn,c)
% Proposal only, no acceptance from ODE. Fix all terminal chart states,
% including lateral/vertical position and speed, in translating frame.
N=round(Tf/H);x=point48(C,V,0,P);x=relative48(x,w,0);if ~dyn,x=x(1:19);end
U=zeros(4,N);for j=1:N,[~,u,ud]=point48(C,V,(j-.5)/N,P);if dyn
 y0=point48(C,V,(j-1)/N,P);y1=point48(C,V,j/N,P);u=ud;u(1)=(y1(21)-y0(21))/H;
 end;U(:,j)=u;end
[A,B]=linear47(P,dyn);n=size(A,1);D=expm([A B;zeros(4,n+4)]*H);Ad=D(1:n,1:n);Bd=D(1:n,n+1:end);S=diag([20 1 1 1]);lo=[0;-1;-1;-1];hi=[20;1;1;1];if dyn,S(1,1)=1000;lo(1)=-1000;hi(1)=1000;end
F=zeros(n,4*N);L=eye(n);for j=N:-1:1,F(:,4*j-3:4*j)=L*Bd*S;L=L*Ad;end;Fi=pinv(F);ok=false;ratio=inf;
for it=1:12
 U=min(hi,max(lo,U));xf=x;for j=1:N,[~,Y]=ode45(@(t,y)actual43(t,y,U(:,j),P,dyn),[0 H],xf,odeset('RelTol',1e-10,'AbsTol',1e-12));xf=Y(end,:)';if any(~isfinite(xf)),return;end;end
 [z,ck]=chart47(xf,c.p,P,dyn);ratio=norm(c.C*z)/c.rad;if ck&&ratio<.05,ok=true;return;end
 U=U+S*reshape(-Fi*z,4,N);
end
end
function [a,status]=compile48(x,U,c,P,H,dyn,env,w,dom,ucap,ns)
% Same proof structure as REV035 but native D2T augmented state and world
% swept geometry under moving frame. Fixed terminal position, no reset.
n=numel(x);N=size(U,2);a=struct('valid',false,'X',zeros(n,N+1),'U',U,'C',zeros(n,n,N+1),'r',nan(1,N+1),'K',zeros(4,n,N),'gain',nan(1,N),'beta',nan(1,N),'err',nan(1,N),'cap',zeros(4,N),'phys',inf,'minForward',inf,'N',N,'domain',dom,'dyn',dyn);a.X(:,1)=x;F=zeros(n,n+4,N);E=F;loc=zeros(n,N);status='HOLD_REJECT';lo=[0;-1;-1;-1];hi=[20;1;1;1];if dyn,lo(1)=-1000;hi(1)=1000;end
for j=1:N
 u=U(:,j);cap=min([ucap,u-lo,hi-u],[],2);if any(cap<=0),status='NO_INPUT_RESERVE';return;end;a.cap(:,j)=cap;
 [tr,ok]=tube48(a.X(:,j),u,P,H,dyn,ns);if ~ok,status='NOMINAL_TAYLOR_REJECT';return;end
 [F(:,:,j),E(:,:,j),pm,ok,mv]=map48(tr,a.X(:,j),u,P,H,dyn,dom,cap,env,w,(j-1)*H);if ~ok,status='WORLD_TUBE_OR_MAP_REJECT';return;end
 a.X(:,j+1)=tr.endState;loc(:,j)=tr.loc;a.phys=min(a.phys,pm);a.minForward=min(a.minForward,mv);
end
% Extract original chart from full state; penalize normal directions too.
ix=[2:4,5:7,8:10,11:13,14:15,17:18];if dyn,ix=[ix,20:21];end;L=zeros(numel(ix),n);for j=1:numel(ix),L(j,ix(j))=1;end;C0=c.C*L;normal=null(L);P0=C0'*C0+normal*normal';a.C(:,:,N+1)=chol((P0+P0')/2);Ci=a.C(:,:,N+1)\eye(n);[z,ck]=chart47(a.X(:,end),c.p,P,dyn);status='TERMINAL_CENTER_REJECT';if ~ck,return;end
 a.r(N+1)=.98*min([c.rad-norm(c.C*z);a.X(1,end)/norm(Ci(1,:));-a.X(16,end)/norm(Ci(16,:))]);if a.r(N+1)<=0,return;end
% All nonlinear uncertainty stays in certified map error E and local error.
% Riccati only chooses K/metric; every transition is checked independently.
status='BACKWARD_RADIUS_REJECT';Q=.01*eye(n);R=diag([.02 .2 .2 .2]);if dyn,R(1,1)=1e-5;end
for j=N:-1:1
 M=F(:,1:n,j);B=F(:,n+1:end,j);C1=a.C(:,:,j+1);S=C1'*C1;K=-(R+B'*S*B)\(B'*S*M);A=M+B*K;S0=Q+A'*S*A+K'*R*K;C=chol((S0+S0')/2);Ci=C\eye(n);Er=E(:,:,j);
 gain=norm(C1*A*Ci,2)+norm(abs(C1)*Er*abs([eye(n);K]*Ci),2);beta=norm(C1*B,2)+norm(abs(C1)*Er(:,n+1:end),2);err=norm(abs(C1)*loc(:,j));
 % Component boxes imply six block domains (plus individual T,Tdot).
 sg=domain_gain48(Ci,dyn);ug=vecnorm(K*Ci,2,2);rr=min([dom./max(sg,realmin);a.cap(:,j)./max(ug,realmin);(a.r(j+1)-err)/max(gain,realmin)]);
 if ~isfinite(rr)||rr<=0,return;end;a.r(j)=.999*rr;a.C(:,:,j)=C;a.K(:,:,j)=K;a.gain(j)=gain;a.beta(j)=beta;a.err(j)=err;
end
for j=1:N
 Ci=a.C(:,:,j)\eye(n);if a.gain(j)*a.r(j)+a.err(j)>a.r(j+1)||any(domain_gain48(Ci,dyn)*a.r(j)>dom)||any(vecnorm(a.K(:,:,j)*Ci,2,2)*a.r(j)>a.cap(:,j)),status='RECHECK_REJECT';return;end
end
a.mapF=F;a.mapE=E;a.mapLoc=loc; % retain signed bounds for REV049 point filter
a.valid=true;status='CERTIFIED_MOVING_FUNNEL';
end
function sg=domain_gain48(Ci,dyn)
ix={1:4,5:7,8:10,11:13,14:16,17:19};if dyn,ix=[ix,{20,21}];end;sg=cellfun(@(j)norm(Ci(j,:),2),ix)';
end
function [u,alpha,ok,post]=select48(a,j,x,nom)
% Certified line toward clipped nominal; alpha=0 is universal witness.
% Not a full-box minimizer. No repeated numerical optimization, no slack.
u=[];alpha=0;ok=false;post=-inf;if ~a.valid||j<1||j>a.N||j~=floor(j)||numel(x)~=size(a.X,1)||numel(nom)~=4||any(~isfinite([x(:);nom(:)])),return;end
 if abs(norm(x(1:4))-1)>1e-8||abs(norm(x(14:16))-1)>1e-8||abs(x(14:16)'*x(17:19))>1e-8,return;end
 d=x-a.X(:,j);s=norm(a.C(:,:,j)*d);if s>a.r(j),return;end
 lo=[0;-1;-1;-1];hi=[20;1;1;1];if a.dyn,lo(1)=-1000;hi(1)=1000;end
 fb=a.K(:,:,j)*d;ub=a.U(:,j)+fb;v=min(hi,max(lo,nom))-ub;id=abs(v)>0;alpha=1;remain=a.r(j+1)-a.gain(j)*s-a.err(j);if remain<0,return;end
 if any(id),alpha=min(alpha,min(.99*(a.cap(id,j)-abs(fb(id)))./abs(v(id))));end
 if norm(v)>0,alpha=min(alpha,.99*remain/max(a.beta(j)*norm(v),realmin));end
 alpha=max(0,min(1,alpha));u=ub+alpha*v;post=remain-a.beta(j)*norm(u-ub);ok=post>=0&&all(abs(u-a.U(:,j))<=a.cap(:,j))&&all(u>=lo&u<=hi);if ~ok,u=[];end
end
function r=dt_avoidance_filter48(P,H)
% Full moving-frame RAW/D2T attempt. Finite robust funnel + independent
% moving terminal core. Fixed obstacle scenes, speed preserved by proof.
rows=cell(0,19);audit=cell(0,12);bad=false;cnt=0;mg=(P.m+P.mL)*P.gravity;
% Two routes with different scenes; lateral direction no hard-coded priority.
for sc=[1 4],for sp=[.5 1],for dyn=[false true]
 route=1;if sc==4,route=2;end;[env,p,w,d,amp,Tf]=scene48(P,H,sc,route,sp);[C,V]=path48(p,w,d,amp,Tf,P);[ct,~,~]=cert_path48(C,P,env,12);[et,pf]=terminal48(env,p,w,Tf); % terminal core in moving frame
 e=et;e.b=e.b-e.n'*(w*Tf);c=local_design47(P,H,dyn,true,e,p);ratio=inf;it=0;cert=false;status='CT_OR_CORE_REJECT';tshoot=NaN;tcompile=NaN;rp=NaN;rv=NaN;ph=NaN;mf=NaN;fr=NaN;ms=NaN;done=0;enderr=NaN;minv=NaN;
 if ct>=0&&c.valid&&c.rad*norm(c.d(10:12))<sp
  tm=tic;[U,x,ratio,it,ok]=shoot48(C,V,Tf,w,P,H,dyn,c);tshoot=1000*toc(tm);status='SHOOT_REJECT';
  if ok
   tm=tic;for dom=[1e-4 3e-5],cap=5*dom*ones(4,1);if dyn,cap(1)=100*dom;end;[a,status]=compile48(x,U,c,P,H,dyn,env,w,dom,cap,max(12,ceil(H/.001)));if a.valid,cert=true;break;end,end;tcompile=1000*toc(tm);
  end
  if cert
   cnt=cnt+1;Ci=a.C(:,:,1)\eye(numel(x));rp=a.r(1)*norm(Ci(8:10,:),2);rv=a.r(1)*norm(Ci(11:13,:),2);ph=a.phys;mf=a.minForward;fr=0;ms=0;xx=x;xx(11:13)=xx(11:13)+w;minv=inf;N=a.N;
   for j=1:N+12
    t0=(j-1)*H;y=relative48(xx,w,t0);tm=tic;off=zeros(4,1);if ~dyn,off(1)=mg;end
    if j<=N,nom=a.U(:,j)+[.1;.01;-.01;0];[u,f,yes,post]=select48(a,j,y,nom);else,[u,~,yes,f]=local_input47(y,c,P,off);post=NaN;end
    dtms=1000*toc(tm);ms=max(ms,dtms);fr=max(fr,f);if ~yes,bad=true;break;end
    [~,Y]=ode45(@(t,z)actual43(t,z,u,P,dyn),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));pm=inf;vv=inf;
    for l=1:size(Y,1),z=Y(l,:)';T=u(1);if dyn,T=z(20);end;pm=min(pm,phys48(z,zeros(6,1),[T T],u(2:4),zeros(3,1),P,env,zeros(3,1),0));vv=min(vv,w'*z(11:13)/sp);end
    xx=Y(end,:)';y=relative48(xx,w,j*H);if j<=N,rr=norm(a.C(:,:,j+1)*(y-a.X(:,j+1)))/a.r(j+1);else,rr=norm(c.C*chart47(y,c.p,P,dyn))/c.rad;end
    if j==N,enderr=norm(y(8:10)-p);end;minv=min(minv,vv);bad=bad||rr>1+1e-5||pm<-1e-8||vv<=0;done=done+1;audit(end+1,:)={sc,sp,dyn,j,rr,pm,vv,dtms,f,post,xx(8),norm(y(8:10)-p)}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={sc,sp,dyn,H,Tf,ct,cert,status,ratio,it,rp,rv,ph,mf,fr,ms,done,enderr,minv}; %#ok<AGROW>
 % Offline times stored separately to avoid confusing with online selector.
 if ~exist('timing','var'),timing=cell(0,5);end;timing(end+1,:)={sc,sp,dyn,tshoot,tcompile}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Native RAW/D2T moving-frame held-input avoidance funnel attempt with exact Taylor nominal tube, signed interval variational maps, robust all-part world swept geometry and strictly positive forward speed. Backward ellipsoid inclusion into moving terminal core; accepted states only, retained phase. Nominal correction line, no global QP optimum. Offline cost separate; zero certified cases is FAIL_CHECK, not physical impossibility.','cases',cell2table(rows,'VariableNames',{'Scene','Speed','D2T','H','Duration','CTBound','Certified','Status','ShootingRatio','Iterations','PosOuterRadius','VelOuterRadius','PhysicalBound','ForwardBound','MaxNominalFraction','MaxSelectMs','AuditSteps','RejoinPositionError','MinSampleForward'}),'audit',cell2table(audit,'VariableNames',{'Scene','Speed','D2T','Step','Ratio','Physical','ForwardSpeed','SelectMs','NominalFraction','PostReserve','WorldX','RelativePositionError'}),'planCases',cell2table(timing,'VariableNames',{'Scene','Speed','D2T','ShootMs','CompileMs'}));
end
function [cb,vb]=partition48(C,V,level)
cb={C};vb={V};for j=1:level
 a=cell(1,2*numel(cb));b=a;for l=1:numel(cb),[a{2*l-1},a{2*l}]=split47(cb{l});[b{2*l-1},b{2*l}]=split47(vb{l});end;cb=a;vb=b;
end
end
function [x,rad,Tr,taur,nur,ok]=reference_box48(C,V,P,dt)
% Enclose exact CT reference in this cell, including attitude and rates.
[x,u,ud]=point48(C,V,.5,P);rad=inf(6,1);Tr=[-inf inf];taur=inf(3,1);nur=inf;[a,ok]=jet_box47(C,0,1,1,[1;0;0],zeros(3,1),1,P);if ~ok,return;end
hd=cell(3,1);for j=1:3,hd{j}=zeros(3,2);end;hd{1}(1,:)=1;
[b2,~]=normal_interval41(i18cross(a.b,hd,3),3);b1=i18cross(b2,a.b,3);Cc={b1,b2,a.b};om=cell(3,1);qd=cell(3,1);q=qd;
for j=1:3,jj=mod(j,3)+1;ll=mod(j+1,3)+1;col=Cc{jj};dc=cell(3,1);for m=1:3,dc{m}=col{m}(2:3,:).*[1;2];end;om{j}=i18dot(Cc{ll},dc,2);qd{j}=a.q{j}(2,:);q{j}=a.q{j}(1,:);end
wc=i18cross(q,qd,1);dr=zeros(3,3);omax=zeros(3,1);for j=1:3,omax(j)=max(abs(om{j}(1,:)));dr(j,1)=max(abs(om{j}(1,:)-x(4+j)));dr(j,2)=max(abs(q{j}-x(13+j)));dr(j,3)=max(abs(wc{j}-x(16+j)));end
rad=[dt/4*norm(omax);norm(dr(:,1));max(vecnorm(C(1:3,:)-x(8:10)));max(vecnorm(V-x(11:13)));norm(dr(:,2));norm(dr(:,3))];Tr=a.T(1,:);taur=max(abs(a.tau-u(2:4)),[],2);nur=max(abs(2*a.T(3,:)-ud(1)));ok=all(isfinite([rad;Tr(:);taur;nur]));
end
function [f,status]=ct_compile48(C,V,Tf,P,dyn,env,w,c,lev)
% Continuous-time moving reference tube, no assumption of held CT input.
% Use actual interval Jacobian of original dynamics on a convex box
% around reference, not merely a linear tracking approximation.
[cb,vb]=partition48(C,V,lev);N=numel(cb);h=Tf/N;n=19+2*dyn;ix=[2:4,5:7,8:10,11:13,14:15,17:18];if dyn,ix=[ix,20:21];end;L=zeros(numel(ix),n);for j=1:numel(ix),L(j,ix(j))=1;end;S0=c.C*L;U0=null(L);P0=S0'*S0+U0*U0';Q=chol((P0+P0')/2);Qi=Q\eye(n);K=c.K*L;S=c.S;eps0=.001;dom=1e-4;cap=5e-4*ones(4,1);if dyn,cap(1)=.01;end
f=struct('valid',false,'Q',Q,'K',K,'S',S,'eps',eps0,'N',N,'h',h,'r',nan(1,N+1),'rates',zeros(1,N),'endR',zeros(1,N),'minPhysical',inf,'minForward',inf,'C',C,'V',V,'Tf',Tf,'dyn',dyn);status='REFERENCE_DOMAIN_REJECT';
rr=min([dom./max(domain_gain48(Qi,dyn),realmin);cap./max(vecnorm(K*Qi,2,2)+eps0*diag(S),realmin)]);
for j=1:N
 [x,rad,Tr,taur,nur,ok]=reference_box48(cb{j},vb{j},P,h);if ~ok,return;end
 [~,u,ud]=point48(cb{j},vb{j},.5,P);dT=cap(1);if dyn,dT=dom;end;Tr=Tr+[-dT dT];r=rad+dom;tc=taur+cap(2:4);pm=phys48(x,r,Tr,u(2:4),tc,P,env,zeros(3,1),0);if dyn,pm=min(pm,1000-abs(ud(1))-nur-cap(1));end;mv=w'*x(11:13)/norm(w)-r(4);if pm<=1e-8||mv<=0,return;end
 f.minPhysical=min(f.minPhysical,pm);f.minForward=min(f.minForward,mv);
 [lo,hi]=aug_jac48(x(1:19),r,mean(Tr),Tr,u(2:4),[0;tc],P,dyn);A=(lo(1:n,:)+hi(1:n,:))/2;D=max(abs(hi(1:n,:)-A),abs(lo(1:n,:)-A));B=A(:,n+1:end);F=Q*(A(:,1:n)+B*K)*Qi;rate=max(eig((F+F')/2))+norm(abs(Q)*D*abs([eye(n);K]*Qi),2);beta=norm(Q*B*S,2)+norm(abs(Q)*D(:,n+1:end)*abs(S),2);f.rates(j)=max(0,rate+eps0*beta)+1e-10;
end
% r'=rate*r on each cell; end <= next start. This certifies the
% continuous-time boundary (Dini) inequality for every accepted control.
f.r(N+1)=.99*min(c.rad,rr);status='RADIUS_UNDERFLOW';
for j=N:-1:1,f.endR(j)=min(f.r(j+1),rr);f.r(j)=f.endR(j)*exp(-h*f.rates(j));end
if any(~isfinite(f.r))||any(~isfinite(f.rates))||min(f.r)<=0,return;end
f.valid=true;status='CERTIFIED_CT_MOVING_TUBE';
end
function [u,al,ratio,ok]=ct_select48(t,x,nom,f,P)
% At a cell boundary the next certified tube may be larger; fixed phase.
u=[];al=0;ratio=inf;ok=false;if ~f.valid||t<0||t>f.Tf||any(~isfinite([x(:);nom(:)]))||numel(x)~=19+2*f.dyn||numel(nom)~=4,return;end
if abs(norm(x(1:4))-1)>1e-8||abs(norm(x(14:16))-1)>1e-8||abs(x(14:16)'*x(17:19))>1e-8,return;end
j=min(f.N,max(1,floor(t/f.h)+1));s=min(1,max(0,t/f.Tf));[xr,ur,ud]=point48(f.C,f.V,s,P);if f.dyn,ur=ud;else,xr=xr(1:19);end
if x(1:4)'*xr(1:4)<0,x(1:4)=-x(1:4);end;d=x-xr;r=f.r(j)*exp(f.rates(j)*max(0,t-(j-1)*f.h));ratio=norm(f.Q*d)/r;if ratio>1,return;end;ub=ur+f.K*d;v=f.S\(nom-ub);al=min(1,f.eps*r/max(norm(v),realmin));u=ub+f.S*(al*v);ok=true;
end
function r=ct_avoidance_filter48(P,H)
% CT robust tracking tube around each exact non-stopping path. Radius may
% be too tiny for double precision; distinguish theorem and usable radius.
rows=cell(0,16);audit=cell(0,9);bad=false;cnt=0;
for sc=[1 4],for sp=[1 1.5],for dyn=[false true]
 route=1;if sc==4,route=2;end;[env,p,w,d,amp,Tf]=scene48(P,H,sc,route,sp);[C,V]=path48(p,w,d,amp,Tf,P);[m,~,~]=cert_path48(C,P,env,12);[et,pf]=terminal48(env,p,w,Tf);c=local_design47(P,H,dyn,false,et,pf);status='CT_OR_CORE_REJECT';cert=false;rp=NaN;rv=NaN;fr=NaN;ph=NaN;rt=NaN;rate=NaN;aud=0;ratio=NaN;usable=false;tm=tic;
 if m>=0&&c.valid
  for lev=[6 7 8],[f,status]=ct_compile48(C,V,Tf,P,dyn,env,w,c,lev);if f.valid,cert=true;break;end,end
  if cert
   cnt=cnt+1;Qi=f.Q\eye(size(f.Q));rp=f.r(1)*norm(Qi(8:10,:),2);rv=f.r(1)*norm(Qi(11:13,:),2);ph=f.minPhysical;rate=max(f.rates);usable=min(f.r)>1e-8;fr=0;rt=0;ratio=0;
   % Audit exact midpoint witnesses and selector on a physical perturbation
   % if representable. Full-cycle DT replay is a separate test.
   for j=unique(round(linspace(1,f.N,9)))
    t=(j-.5)*f.h;[x,u,ud]=point48(C,V,t/Tf,P);if dyn,u=ud;else,x=x(1:19);end;nom=u+[.1;.01;-.01;0];tt=tic;[u1,al,rr,selOK]=ct_select48(t,x,nom,f,P);if ~selOK,bad=true;break;end;ms=1000*toc(tt);rt=max(rt,ms);fr=max(fr,al);ratio=max(ratio,rr);T=u1(1);if dyn,T=x(20);end;ph0=phys48(x,zeros(6,1),[T T],u1(2:4),zeros(3,1),P,env,zeros(3,1),0);bad=bad||ph0<-1e-8;aud=aud+1;audit(end+1,:)={sc,sp,dyn,j,t,rr,ph0,al,ms}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={sc,sp,dyn,Tf,cert,status,m,rp,rv,ph,rate,fr,rt,usable,aud,1000*toc(tm)}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','CT robust non-stopping avoidance tube: exact reference jets and real-input interval Jacobian, finite phase-dependent ellipsoid radius, logarithmic norm upper bound with feedback and bounded nominal correction, then moving terminal core. Positive radius may be extremely small; point selector audit only, no practical tracking or full-box QP claim.','cases',cell2table(rows,'VariableNames',{'Scene','Speed','D2T','Duration','Certified','Status','ExactPathBound','PositionOuterRadius','VelocityOuterRadius','PhysicalBound','MaxLogRate','MaxNominalFraction','MaxSelectMs','MetricRadiusAbove1eMinus8','AuditPoints','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Scene','Speed','D2T','Cell','Time','Ratio','Physical','NominalFraction','SelectMs'}));
end

% ========================== REV049 ==========================
% Whole-system non-stopping route bank and less conservative input filters.
% All route comparisons start at the same physical state within a case.
function [C,V,B]=poly49(p,pf,w,wf,J0,Tf,d,amp,P)
% Degree 12 Hermite-Bezier: initial derivatives 0..5, final derivatives
% 0..5. Middle control point is the sole free bump coefficient.
N=12;B=zeros(3,N+1);J=[p,w,J0];JF=[pf,-wf,zeros(3,4)];
for j=0:5
 for k=0:j
  f=nchoosek(j,k)*Tf^k*factorial(N-k)/factorial(N);
  B(:,j+1)=B(:,j+1)+f*J(:,k+1);B(:,N-j+1)=B(:,N-j+1)+f*JF(:,k+1);
 end
end
B(:,7)=(B(:,6)+B(:,8))/2+amp*d*4^6/nchoosek(12,6);C=zeros(18,13);C(1:3,:)=B;
for j=1:6
 B=(N-j+1)/Tf*diff(B,1,2);
 if j==1,V=elevate48(B,N);else,C(3*(j-1)+(1:3),:)=elevate48(B/factorial(j-2),N);end
end
C(6,:)=C(6,:)+P.gravity;B=C(1:3,:);
end
function [env,p,w,pf,wf,n,e,Tf,J0,dist]=scene49(P,H,sc,sp)
% Static obstacle positions independent of speed, route and candidate amplitude.
G=CBF_COMMON_GEOMETRY(P);p=[0;0;4];dist=4;ang=0;curve=0;J0=zeros(3,4);
switch sc
 case 1,dist=1.5;
 case 2,dist=2.5;
 case 3,dist=4;
 case 4,dist=4;ang=pi/4;
 case 5,dist=4;ang=pi/3;curve=.35;
 case 6,dist=4;J0(:,1)=[0;.04;0];J0(:,2)=[0;-.01;0];J0(:,3)=[0;.005;0];
 otherwise,error('CBFMethod:Scene49','Unknown scene');
end
n=[cos(ang);sin(ang);0];e=[-sin(ang);cos(ang);0];w=sp*n;wf=sp*(n+curve*e);Tf=ceil(2*dist/sp/H)*H;pf=p+.5*(w+wf)*Tf;
if sc<=3||sc==6
 parts=[obs(p+dist*n,.35),obs(p+dist*n+[0;0;1],.35),obs(p+dist*n+[0;0;2],.35)];
else
 % Two staggered obstacles and a side obstruction, one each at different height.
 if sc==5
  % Fixed geometric baseline, no period/speed dependence in centers.
  [base,~]=poly49(p,p+dist*(2*n+curve*e),n,n+curve*e,zeros(3,4),2*dist,zeros(3,1),0,P);
  a=eval48(base,.375);b=eval48(base,.625);c=eval48(base,.5);
 else,a=[p+3*n;zeros(15,1)];b=[p+5*n;zeros(15,1)];c=[p+4*n;zeros(15,1)];end
 parts=[obs(a(1:3),.35),obs(b(1:3)+[0;0;2],.35),obs(c(1:3)+[0;0;1],.35),obs(c(1:3)+2.2*e+[0;0;1],.35)];
end
env=struct('G',G,'n',[0;0;1],'b',0,'spheres',parts);
end
function [et,margin]=tail49(env,pf,wf,P)
% Common outward support plane of all static spheres. Horizontal ray.
n=wf/norm(wf);b=-inf;
for j=1:numel(env.spheres),o=env.spheres(j);b=max(b,n'*o.center+o.params.radius);end
et=struct('G',env.G,'n',[[0;0;1],n],'b',[0;b]);q=-[0;0;1];pQ=pf-P.cableL*q;hl=et.n'*pf-et.b;hq=et.n'*pQ-et.b;
margin=min([hl-env.G.loadSafetyRadius;hq-env.G.droneSafetyRadius;min(hl,hq)-env.G.cableSafetyRadius]);
if any(et.n'*wf<-1e-12),margin=-inf;end
end
function b=bank49(P,H,sc,sp)
[env,p,w,pf,wf,n,e,Tf,J0,dist]=scene49(P,H,sc,sp);[et,tail]=tail49(env,pf,wf,P);
[C0,V0]=poly49(p,pf,w,wf,J0,Tf,zeros(3,1),0,P);x0=point48(C0,V0,0,P);
% Eight evenly spaced directions in the transverse plane, two magnitudes.
% Directions have no hard-coded priority. Objective is squared deviation
% from the SAME baseline (integral equals positive common factor*amp^2).
b=struct('valid',false,'C',[],'V',[],'env',env,'p',p,'pf',pf,'w',w,'wf',wf,'n',n,'Tf',Tf,'et',et,'tail',tail,'route',NaN,'amp',NaN,'bound',-inf,'fwd',NaN,'initialError',0,'rows',zeros(0,12),'count',0,'baseMin',inf,'dist',dist,'baselineBound',-inf);
for s=linspace(0,1,81),xx=point48(C0,V0,s,P);b.baseMin=min(b.baseMin,geom48(xx(8:10),xx(14:16),0,0,P,env));end
tm=tic;[b.baselineBound,g0,n0]=cert_path48(C0,P,env,11);f0=min(n'*V0);yes0=b.baselineBound>1e-9&&tail>1e-9&&f0>0;
b.rows(end+1,:)=[sc,sp,0,NaN,0,yes0,b.baselineBound,tail,f0,n0,0,1000*toc(tm)];
if yes0,b.valid=true;b.C=C0;b.V=V0;b.route=0;b.amp=0;b.bound=b.baselineBound;b.fwd=f0;b.g=g0;b.count=1;end
for route=1:8
 theta=(route-1)*pi/4;d=cos(theta)*e+sin(theta)*[0;0;1];
 for amp=[1.7 3.1]
  tm=tic;[C,V]=poly49(p,pf,w,wf,J0,Tf,d,amp,P);xi=point48(C,V,0,P);if xi(1:4)'*x0(1:4)<0,xi(1:4)=-xi(1:4);end;er=norm(xi-x0,inf);b.initialError=max(b.initialError,er);
  forward=min(n'*V);[m,g,nleaf]=cert_path48(C,P,env,11);yes=m>1e-9&&tail>1e-9&&forward>0&&er<1e-8;elapsed=1000*toc(tm);
  b.rows(end+1,:)=[sc,sp,route,theta*180/pi,amp,yes,m,tail,forward,nleaf,er,elapsed]; %#ok<AGROW>
  if yes
   b.count=b.count+1;
   if ~b.valid||amp<b.amp||(amp==b.amp&&m>b.bound)
    b.valid=true;b.C=C;b.V=V;b.route=route;b.amp=amp;b.bound=m;b.fwd=forward;b.g=g;
   end
  end
 end
end
end
function r=avoidance_bank49(P,H)
rows=cell(0,20);audit=zeros(0,12);bad=false;cnt=0;
for sc=1:6,for sp=[.5 1 1.5]
 tm=tic;b=bank49(P,H,sc,sp);offline=1000*toc(tm);audit=[audit;b.rows]; %#ok<AGROW>
 er=NaN;re=NaN;minp=NaN;maxTilt=NaN;maxSwing=NaN;minF=NaN;
 if b.valid
  cnt=cnt+1;er=0;minp=inf;maxTilt=0;maxSwing=0;minF=inf;
  [xe,~,~]=point48(b.C,b.V,1,P);ref=[hover(P);(P.m+P.mL)*P.gravity;0];ref(8:10)=b.pf;ref(11:13)=b.wf;re=norm(xe-ref,inf);
  for s=linspace(0,1,21)
   [x,u,~]=point48(b.C,b.V,s,P);minp=min(minp,phys48(x,zeros(6,1),[u(1) u(1)],u(2:4),zeros(3,1),P,b.env,zeros(3,1),0));minF=min(minF,b.n'*x(11:13));R=rot44(x(1:4));maxTilt=max(maxTilt,acosd(max(-1,min(1,R(3,3)))));maxSwing=max(maxSwing,acosd(max(-1,min(1,-x(16)))));
  end
  for dyn=[false true],for s=[0 .25 .5 .75]
   x=point48(b.C,b.V,s,P);if ~dyn,x=x(1:19);end;hh=min(H,(1-s)*b.Tf);[~,Y]=ode45(@(t,y)rhs_path48(t,y,b.C,b.V,s*b.Tf,b.Tf,P,dyn),[0 hh],x,odeset('RelTol',1e-10,'AbsTol',1e-12));xn=point48(b.C,b.V,s+hh/b.Tf,P);if ~dyn,xn=xn(1:19);end;if xn(1:4)'*Y(end,1:4)'<0,xn(1:4)=-xn(1:4);end;er=max(er,norm(Y(end,:)'-xn,inf));
  end,end
  bad=bad||er>1e-7||re>1e-7||minp<-1e-8||minF<=0;
 end
 bad=bad||b.initialError>1e-8;rows(end+1,:)={sc,sp,b.dist,b.Tf,b.valid,b.count,b.route,b.amp,b.bound,b.tail,b.fwd,b.baseMin,b.baselineBound,b.initialError,er,re,minp,maxTilt,maxSwing,offline}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&cnt>0,'scope','Fixed scenes, unmodified baseline plus eight transverse directions and two amplitudes; exact common initial physical state and forward velocity, CT all-time whole-part certificate plus clear moving ray. Scene 5 changes heading; scene 6 has nonzero initial acceleration/jerk/snap. Candidate minimum squared deviation only within finite bank. No CT/DT filter proof from center path alone.','cases',cell2table(rows,'VariableNames',{'Scene','Speed','ObstacleDistance','Duration','Certified','CertifiedRoutes','SelectedRoute','Offset','PathBound','RayBound','ForwardBound','BaselineSampleGeometry','BaselineCertificate','InitialStateError','ODEError','RejoinError','MinPhysicalSample','MaxTiltDeg','MaxCableDeg','OfflineMs'}),'audit',array2table(audit,'VariableNames',{'Scene','Speed','Route','AngleDeg','Offset','Certified','PathBound','RayBound','ForwardBound','Leaves','InitialStateError','CertMs'}));
end
function [u,ok,active]=project49(nom,lo,hi,row,rhs,sc)
% Exact scalar dual of weighted projection onto box intersect halfspace.
% Min ||diag(1./sc)*(u-nom)||^2/2 subject row*u<=rhs.
u=min(hi,max(lo,nom));ok=false;active=false;if row*u<=rhs,ok=true;return;end
active=true;v=lo;v(row<0)=hi(row<0);if row*v>rhs,return;end
% Bracket multiplier by the clipping breakpoints, then bisection.
a=row(:).*sc.^2;ii=abs(a)>0;if ~any(ii),return;end
L=0;U=max([1;abs((nom(ii)-lo(ii))./a(ii));abs((nom(ii)-hi(ii))./a(ii))]);
for j=1:64,m=.5*(L+U);v=min(hi,max(lo,nom-m*a));if row*v<=rhs,U=m;else,L=m;end,end
u=min(hi,max(lo,nom-U*a));ok=row*u<=rhs&&all(u>=lo&u<=hi);
end
function [u,ok,active,res]=ct_full49(t,x,nom,f,P)
% Exact affine CBF derivative in the certified REV048 reference domain.
% Same r(t), terminal set and physical tube; use entire proved input box.
u=[];ok=false;active=false;res=-inf;
[ub,~,~,yes]=ct_select48(t,x,nom,f,P);if ~yes,return;end
j=min(f.N,max(1,floor(t/f.h)+1));[xr,ur,ud]=point48(f.C,f.V,t/f.Tf,P);if f.dyn,ur=ud;else,xr=xr(1:19);end
if x(1:4)'*xr(1:4)<0,x(1:4)=-x(1:4);end;d=x-xr;R=f.r(j)*exp(f.rates(j)*max(0,t-(j-1)*f.h));v=f.Q*d;B=R^2-v'*v;if B<0,return;end
cap=5e-4*ones(4,1);lo=[0;-1;-1;-1];hi=[20;1;1;1];sc=[20;1;1;1];if f.dyn,cap(1)=.01;lo(1)=-1000;hi(1)=1000;sc(1)=1000;end
lo=max(lo,ur-cap);hi=min(hi,ur+cap);if any(lo>hi),return;end
fr=actual43(t,xr,ur,P,f.dyn);fx=actual43(t,x,ur,P,f.dyn);p=2*v'*f.Q;row=zeros(1,4);
for k=1:4,e=zeros(4,1);e(k)=1;row(k)=p*(actual43(t,x,ur+e,P,f.dyn)-fx);end
rhs=2*f.rates(j)*R^2+4*B-p*(fx-fr)+row*ur;
[u,ok,active]=project49(nom,lo,hi,row,rhs,sc);if ~ok
 % Original certified line is a witness, not an unsafe relaxation.
 u=ub;ok=all(u>=lo&u<=hi)&&row*u<=rhs;
end
res=rhs-row*u;if ~ok,u=[];end
end
function r=ct_affine_filter49(P,H)
rows=cell(0,13);audit=cell(0,10);bad=false;cnt=0;
for sc=[3 4],for dyn=[false true]
 b=bank49(P,H,sc,1);status='BANK_OR_CORE_REJECT';valid=false;rp=NaN;old=NaN;new=NaN;ms=NaN;nsel=0;act=0;res=NaN;tm=tic;
 if b.valid
  c=local_design47(P,H,dyn,false,b.et,b.pf);
  if c.valid
   [f,status]=ct_compile48(b.C,b.V,b.Tf,P,dyn,b.env,b.w,c,7);valid=f.valid;
   if valid
    cnt=cnt+1;Qi=f.Q\eye(size(f.Q));rp=f.r(1)*norm(Qi(8:10,:),2);old=0;new=0;ms=0;res=inf;
    for j=unique(round(linspace(1,f.N,9)))
     t=(j-.5)*f.h;[x,u,ud]=point48(b.C,b.V,t/b.Tf,P);if dyn,u=ud;else,x=x(1:19);end
     for trial=1:2
      % Exact center and physical chart perturbation, if representable.
      xx=x;if trial==2,zz=chart47(x,x(8:10),P,dyn);dr=f.r(j)*exp(f.rates(j)*f.h/2)/max(norm(f.Q(:,8)),realmin);zz(7)=zz(7)+.5*dr;xx=unchart47(zz,x(8:10),P,dyn);end
      nom=u+[.1;.01;-.01;.002];[uo,~,~,oo]=ct_select48(t,xx,nom,f,P);if ~oo,continue;end;tt=tic;[un,yes,ac,rr]=ct_full49(t,xx,nom,f,P);dtms=1000*toc(tt);if ~yes,bad=true;continue;end
      sca=[20;1;1;1];if dyn,sca(1)=1000;end;eo=norm((uo-nom)./sca);en=norm((un-nom)./sca);bad=bad||en>eo+1e-10;nsel=nsel+1;act=act+ac;old=max(old,eo);new=max(new,en);ms=max(ms,dtms);res=min(res,rr);audit(end+1,:)={sc,dyn,j,trial,eo,en,ac,rr,dtms,eo-en}; %#ok<AGROW>
     end
    end
    bad=bad||nsel==0;
   end
  end
 end
 rows(end+1,:)={sc,dyn,b.route,valid,status,rp,nsel,act,old,new,res,ms,1000*toc(tm)}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&cnt>0,'scope','Affine CT time-varying funnel CBF in full previously certified reference input box, exact weighted projection with one row. Center and representable physical perturbation audit; no full continuous closed-loop or regularity/WCET claim.','cases',cell2table(rows,'VariableNames',{'Scene','D2T','Route','Certified','Status','PositionOuterRadius','SelectorChecks','ActiveRows','MaxOldCost','MaxNewCost','MinRowResidual','MaxSelectMs','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Scene','D2T','Cell','Trial','OldCost','NewCost','Active','Residual','SelectMs','CostImprovement'}));
end
function [yes,margin]=signed_gate49(a,j,d,u)
% Actual signed endpoint bound plus componentwise interval errors.
v=[d;u-a.U(:,j)];C=a.C(:,:,j+1);F=a.mapF(:,:,j);E=a.mapE(:,:,j);err=a.mapLoc(:,j);
margin=a.r(j+1)-norm(C*F*v)-norm(abs(C)*(E*abs(v)+err));yes=margin>=0&&all(abs(u-a.U(:,j))<=a.cap(:,j));
end
function [u,f,ok,post]=dt_signed49(a,j,x,nom)
% Convex gate along segment from certified feedback to clipped nominal.
% Retain old line witness; only increase its allowed nominal fraction.
[u,f,ok,post]=select48(a,j,x,nom);if ~ok,return;end
lo=[0;-1;-1;-1];hi=[20;1;1;1];if a.dyn,lo(1)=-1000;hi(1)=1000;end
d=x-a.X(:,j);ub=a.U(:,j)+a.K(:,:,j)*d;v=min(hi,max(lo,nom))-ub;
[yes,~]=signed_gate49(a,j,d,u);if ~yes,return;end
[yes,mar]=signed_gate49(a,j,d,ub+v);if yes,u=ub+v;f=1;post=mar;return;end
L=f;U=1;for k=1:24,m=.5*(L+U);[yes,~]=signed_gate49(a,j,d,ub+m*v);if yes,L=m;else,U=m;end,end
[yes,mar]=signed_gate49(a,j,d,ub+L*v);if yes,u=ub+L*v;f=L;post=mar;end
end
function r=dt_signed_filter49(P,H)
% Isolate actual held endpoint gate on short, nonzero-speed straight tube.
% No claim that this benchmark alone completes obstacle avoidance.
rows=cell(0,14);audit=cell(0,11);cnt=0;bad=false;mg=(P.m+P.mL)*P.gravity;
for dyn=[false true],for sp=[.5 1 1.5]
 [env,p,w,~,~,Tf]=scene48(P,H,4,1,sp);[et,pf]=terminal48(env,p,w,Tf); % start AFTER all obstacles
 c=local_design47(P,H,dyn,true,et,pf);off=[mg;0;0;0];if dyn,off(1)=0;end;x=unchart47(zeros(size(c.C,1),1),pf,P,dyn);N=8;U=repmat(off,1,N);status='CORE_REJECT';cert=false;old=NaN;new=NaN;rp=NaN;ms=NaN;done=0;minp=NaN;maxratio=NaN;tm=tic;
 if c.valid
  [a,status]=compile48(x,U,c,P,H,dyn,env,w,1e-4,[.01;.0005;.0005;.0005],max(12,ceil(H/.001)));cert=a.valid;
  if cert
   cnt=cnt+1;Ci=a.C(:,:,1)\eye(numel(x));rp=a.r(1)*norm(Ci(8:10,:),2);xx=x;xx(11:13)=xx(11:13)+w;old=0;new=0;ms=0;minp=inf;maxratio=0;
   for j=1:N
    y=relative48(xx,w,(j-1)*H);nom=off+[.001;.0001;-.0002;.0001];[~,fo,oo,~]=select48(a,j,y,nom);tt=tic;[u,fn,ok,mar]=dt_signed49(a,j,y,nom);dtms=1000*toc(tt);if ~ok||~oo,bad=true;break;end
    [~,Y]=ode45(@(t,z)actual43(t,z,u,P,dyn),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));pm=inf;for l=1:size(Y,1),z=Y(l,:)';T=u(1);if dyn,T=z(20);end;pm=min(pm,phys48(z,zeros(6,1),[T T],u(2:4),zeros(3,1),P,env,zeros(3,1),0));end
    xx=Y(end,:)';ye=relative48(xx,w,j*H);rr=norm(a.C(:,:,j+1)*(ye-a.X(:,j+1)))/a.r(j+1);bad=bad||fn<fo-1e-12||rr>1+1e-5||pm<-1e-8;old=max(old,fo);new=max(new,fn);ms=max(ms,dtms);minp=min(minp,pm);maxratio=max(maxratio,rr);done=done+1;audit(end+1,:)={dyn,sp,j,fo,fn,mar,rr,pm,w'*xx(11:13)/sp,dtms,fn-fo}; %#ok<AGROW>
   end
  end
 end
 rows(end+1,:)={dyn,sp,cert,status,rp,old,new,done,minp,maxratio,ms,c.rad,H,1000*toc(tm)}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&cnt>0,'scope','Signed endpoint convex gate vs scalar norm gate in true RAW/D2T held model on a short translated terminal tube; physically certified all holds. Not a full-box optimum or general avoidance funnel.','cases',cell2table(rows,'VariableNames',{'D2T','Speed','Certified','Status','PositionOuterRadius','MaxOldFraction','MaxNewFraction','Steps','MinPhysical','MaxRatio','MaxSelectMs','CoreRadius','H','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'D2T','Speed','Step','OldFraction','NewFraction','Reserve','EndRatio','Physical','ForwardSpeed','SelectMs','Improvement'}));
end
function r=dt_avoidance_bank49(P,H)
% Selected same-initial-state CT route, independently compile actual held
% maneuver. Straight base scenes only: moving-frame endpoint p is exact.
rows=cell(0,16);audit=cell(0,11);cnt=0;bad=false;mg=(P.m+P.mL)*P.gravity;
for sc=[2 3],for dyn=[false true]
 sp=.5;if sc==3,sp=1;end;b=bank49(P,H,sc,sp);cert=false;status='BANK_OR_CORE_REJECT';ratio=inf;it=0;rp=NaN;old=NaN;new=NaN;done=0;ms=NaN;phys=NaN;minv=NaN;tm=tic;
 if b.valid
  et=b.et;et.b=et.b-et.n'*(b.w*b.Tf);c=local_design47(P,H,dyn,true,et,b.p);
  if c.valid&&c.rad*norm(c.d(10:12))<norm(b.w)
   [U,x,ratio,it,yes]=shoot48(b.C,b.V,b.Tf,b.w,P,H,dyn,c);status='SHOOT_REJECT';
   if yes
    dom=1e-4;cap=5*dom*ones(4,1);if dyn,cap(1)=100*dom;end;[a,status]=compile48(x,U,c,P,H,dyn,b.env,b.w,dom,cap,max(12,ceil(H/.001)));cert=a.valid;
   end
   if cert
    cnt=cnt+1;Ci=a.C(:,:,1)\eye(numel(x));rp=a.r(1)*norm(Ci(8:10,:),2);xx=x;xx(11:13)=xx(11:13)+b.w;old=0;new=0;ms=0;phys=inf;minv=inf;
    for j=1:a.N+8
     y=relative48(xx,b.w,(j-1)*H);tt=tic;fo=NaN;fn=NaN;
     if j<=a.N,nom=a.U(:,j)+[.001;.0001;-.0002;.0001];[~,fo,oo,~]=select48(a,j,y,nom);[u,fn,ok,~]=dt_signed49(a,j,y,nom);ok=ok&&oo;else,nom=[mg;0;0;0];if dyn,nom(1)=0;end;[u,~,ok,fn]=local_input47(y,c,P,nom);end
     dtms=1000*toc(tt);if ~ok,bad=true;break;end;ms=max(ms,dtms);
     [~,Y]=ode45(@(t,z)actual43(t,z,u,P,dyn),linspace(0,H,5),xx,odeset('RelTol',1e-12,'AbsTol',1e-14));pm=inf;vv=inf;for l=1:size(Y,1),z=Y(l,:)';T=u(1);if dyn,T=z(20);end;pm=min(pm,phys48(z,zeros(6,1),[T T],u(2:4),zeros(3,1),P,b.env,zeros(3,1),0));vv=min(vv,b.n'*z(11:13));end
     xx=Y(end,:)';ye=relative48(xx,b.w,j*H);if j<=a.N,rr=norm(a.C(:,:,j+1)*(ye-a.X(:,j+1)))/a.r(j+1);old=max(old,fo);new=max(new,fn);bad=bad||fn<fo-1e-12;else,rr=norm(c.C*chart47(ye,c.p,P,dyn))/c.rad;end
     bad=bad||rr>1+1e-5||pm<-1e-8||vv<=0;phys=min(phys,pm);minv=min(minv,vv);done=done+1;audit(end+1,:)={sc,dyn,j,rr,pm,vv,fo,fn,dtms,norm(ye(8:10)-b.p),xx(8)}; %#ok<AGROW>
    end
   end
  end
 end
 rows(end+1,:)={sc,sp,dyn,b.route,b.valid,cert,status,ratio,it,rp,old,new,done,phys,minv,1000*toc(tm)}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&cnt>0,'scope','Selected CT whole-system route is only a proposal; independent RAW/D2T actual hold shooting and robust backward inclusion, signed endpoint selector, moving terminal continuation. Zero certified cases FAIL_CHECK, not physical impossibility. Offline computation not real-time.','cases',cell2table(rows,'VariableNames',{'Scene','Speed','D2T','Route','CTCertified','DTCertified','Status','ShootingRatio','Iterations','PositionOuterRadius','MaxOldFraction','MaxNewFraction','Steps','MinPhysical','MinForward','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'Scene','D2T','Step','Ratio','Physical','ForwardSpeed','OldFraction','NewFraction','SelectMs','RelativePositionError','WorldX'}));
end

function c=ray_design50(P,H,dyn,dt)
% Eliminate positions AND horizontal velocities: exact translation/Galilean
% symmetry. Vertical velocity remains in the feedback state to avoid descent.
[A0,B0]=linear47(P,dyn);n=size(A0,1);ix=[1:6 12:16];if dyn,ix=[ix 17:18];end
A=A0(ix,ix);B=B0(ix,:);m=numel(ix);F=expm([A B;zeros(4,m+4)]*H);Ad=F(1:m,1:m);Bd=F(1:m,m+1:end);
Q=diag([4*ones(1,3),.5*ones(1,3),2,6*ones(1,2),ones(1,2)]);R=diag([.2 1 1 1]);S=diag([20 1 1 1]);if dyn,Q=blkdiag(Q,diag([.1 .002]));R(1,1)=1e-4;S(1,1)=1000;end
[K,~]=riccati(Ad,Bd,Q,R);c=struct('valid',false,'dyn',dyn,'dt',dt,'ix',ix,'A',A0,'B',B0,'K',K,'S',S,'C',eye(m),'rad',0,'eps',0,'rate',NaN,'D',NaN,'V',NaN,'Qbuf',NaN,'ph',NaN,'d',zeros(n,1),'uc',zeros(4,1));
if dt,F=Ad+Bd*K;if max(abs(eig(F)))>=1,return;end;L=reshape((eye(m*m)-kron(F',F'))\Q(:),m,m);else,F=A+B*K;if max(real(eig(F)))>=0,return;end;L=reshape(-(kron(eye(m),F')+kron(F',eye(m)))\Q(:),m,m);end
L=(L+L')/2;[C,flag]=chol(L);if flag,return;end;Ci=C\eye(m);c.C=C;d0=vecnorm(Ci,2,2);
if dt,rho=norm(C*F*Ci,2);gap=1-rho;gain=norm(C*Bd*S,2);else,Z=Ci'*(F'*L+L*F)*Ci;rho=.5*max(eig((Z+Z')/2));gap=-rho;gain=norm(C*B*S,2);end
if gap<=0,return;end;ep=gap/(4*max(gain,eps));uc=vecnorm(K*Ci,2,2)+diag(S)*ep;d=zeros(n,1);c.eps=ep;c.uc=uc;
if dt,E=expm([abs(A) abs(B);zeros(4,m+4)]*H);lin=E(1:m,:)*[d0;uc];W=expm([abs(A) eye(m);zeros(m,2*m)]*H);W=W(1:m,m+1:end);d(ix)=1.2*lin+1e-10;else,d(ix)=d0;W=eye(m);lin=d0;end
% Empty plane list: physical bounds only; geometry is proved separately.
env=struct('G',CBF_COMMON_GEOMETRY(P),'n',zeros(3,0),'b',zeros(0,1));
for r=10.^(-10:.2:0)
 [rc,ph]=remainder47(d,uc,r,P,dyn,env,zeros(3,1));if any(~isfinite(rc))||min(ph)<=0,continue;end
 rate=rho+gain*ep+norm(abs(C)*W*rc(ix))*r;
 if dt,ok=all(lin+W*rc(ix)*r<d(ix))&&rate<1;fac=H/(1-rate);else,ok=rate<0;fac=-1/rate;end
 if ~ok,continue;end
 % |a_L,xy| <= Ahs*s and |v_L,z| <= dz*s for complete hold/CT.
 Ahs=P.gravity*norm(d(13:14))+norm(rc(10:11))*r;
 c.valid=true;c.rad=r;c.rate=rate;c.D=fac*d(12);c.V=fac*Ahs;c.Qbuf=2*P.cableL*norm(d(13:14));c.d=d;c.ph=min(ph);c.Ahs=Ahs;c.rc=rc;
end
if dt&&c.valid
 E=expm([abs(A0) abs(B0);zeros(4,n+4)]*H);c.holdE=E(1:n,:);W=expm([abs(A0) eye(n);zeros(n,2*n)]*H);c.holdW=W(1:n,n+1:end);F=expm([A0 B0;zeros(4,n+4)]*H);c.holdF=F(1:n,:);
end
end
function r=ray_support50(n,G,P)
r=max([G.loadSafetyRadius,G.droneSafetyRadius-P.cableL*n(3),G.cableSafetyRadius+max(0,-P.cableL*n(3))]);
end
function [m,bv,bp]=ray_rows50(p,v,s,N,b,c,P,G)
bv=N(1:2,:)'*v(1:2)-vecnorm(N(1:2,:),2,1)'*c.V*s;bp=N'*p-b(:);for j=1:size(N,2),bp(j)=bp(j)-ray_support50(N(:,j),G,P)-(abs(N(3,j))*c.D+c.Qbuf)*s;end
m=min([bv;bp]);
end
function [ok,N,b,s,margin]=ray_member50(x,c,P,env)
% One COMMON controller, independent of the chosen normal for each sphere.
% The finite normal bank is a sufficient subset of the continuous-normal union.
[z,good]=chart47(x,zeros(3,1),P,c.dyn);s=norm(c.C*z(c.ix));N=[0;0;1];b=0;margin=-inf;ok=false;if ~good||~c.valid||s>c.rad*(1+1e-10),return;end
p=x(8:10);v=x(11:13);G=env.G;[~,~,g]=ray_rows50(p,v,s,N,b,c,P,G);if g<0,return;end;margin=g;
D=[0 0;0 0;1 -1];for a=(0:31)*2*pi/32,for z0=[-.7071067811865475 0 .7071067811865475],D(:,end+1)=[sqrt(1-z0*z0)*cos(a);sqrt(1-z0*z0)*sin(a);z0];end,end
for j=1:numel(env.spheres)
 o=env.spheres(j);R=o.params.radius;d=D;
 % Add exact closest-ray normals for both endpoints, as extra candidates.
 for pp=[p,p-P.cableL*x(14:16)]
  r=pp-o.center;w=[v(1:2);0];t=0;if norm(w)>0,t=max(0,-r'*w/(w'*w));end;r=r+t*w;if norm(r)>1e-12,d(:,end+1)=r/norm(r);end
 end
 bb=d'*o.center+R;[~,vv,gg]=ray_rows50(p,v,s,d,bb,c,P,G);valid=vv>=0&gg>=0;if ~any(valid),margin=-inf;return;end;gg(~valid)=-inf;[g,k]=max(gg);N(:,end+1)=d(:,k);b(end+1,1)=bb(k);margin=min(margin,g);
end
ok=true;
end
function [u,frac]=ray_input50(x,c,P,nom)
z=chart47(x,zeros(3,1),P,c.dyn);z=z(c.ix);s=norm(c.C*z);off=[(P.m+P.mL)*P.gravity;0;0;0];if c.dyn,off(1)=0;end;u=off+c.K*z;w=c.S\(nom-u);frac=min(1,c.eps*s/max(norm(w),realmin));u=u+c.S*(frac*w);
end
function dx=ray_rhs50(t,x,c,P,nom)
u=ray_input50(x,c,P,nom);dx=actual43(t,x,u,P,c.dyn);
end
function [yes,res,ph]=ray_hold50(x,u,c,P,H,env,N,b)
% Independent full input candidate: no fixed feedback restriction. Exact
% linear center + quadratic nonlinear remainder; bootstrap all hold states.
yes=false;res=-inf;ph=-inf;[z,good]=chart47(x,zeros(3,1),P,c.dyn);if ~good||~c.valid,return;end
n=numel(z);p=x(8:10);v=x(11:13);z(7:11)=0;du=u;if ~c.dyn,du(1)=du(1)-(P.m+P.mL)*P.gravity;end
lin=c.holdE*[abs(z);abs(du)];W=c.holdW;
d=1.5*lin+1e-11;ee=struct('G',env.G,'n',zeros(3,0),'b',zeros(0,1));
for it=1:12
 [rc,ph0]=remainder47(d,abs(du),1,P,c.dyn,ee,zeros(3,1));if any(~isfinite(rc))||min(ph0)<0,return;end;need=lin+W*rc;if all(need<d),break;end;d=1.1*max(d,need)+1e-11;
end
if any(need>=d),return;end
% Whole hold geometry with actual horizontal initial drift; all parts.
ph=min(ph0);for j=1:size(N,2),a=N(:,j);h=a'*p-b(j)-ray_support50(a,env.G,P)+min(0,H*a(1:2)'*v(1:2))-abs(a)'*d(7:9)-2*P.cableL*norm(d(13:14));ph=min(ph,h);end
if ph<0,return;end
q=c.holdF*[z;du];er=W*rc;q(7:9)=q(7:9)+p+H*[v(1:2);0];q(10:11)=q(10:11)+v(1:2);
s=norm(c.C*q(c.ix))+norm(abs(c.C)*er(c.ix));[~,vv,gg]=ray_rows50(q(7:9),q(10:12),s,N,b,c,P,env.G);vv=vv-abs(N(1:2,:))'*er(10:11);gg=gg-abs(N)'*er(7:9);res=min([c.rad-s;vv;gg]);yes=res>=0;
end
function r=free_state_kernel50(P,H)
% Fixed world obstacles. Independent p,v sampling: NO reference phase.
rows=cell(0,15);audit=cell(0,12);bad=false;cnt=0;G=CBF_COMMON_GEOMETRY(P);env=struct('G',G,'spheres',[obs([4;0;4],.35),obs([4;0;5],.35),obs([4;0;6],.35)]);
for dt=[false true],for dyn=[false true]
 c=ray_design50(P,H,dyn,dt);accepted=0;tested=0;rep=0;minphys=inf;maxratio=0;gate=0;nominal=0;minres=inf;maxms=0;
 if c.valid
  cnt=cnt+1;for px=[0 2 6],for py=[-2 0 2],for sp=[.5 1.5],for dir=[0 pi/2 pi],for level=[0 .5]
   z=zeros(size(c.A,1),1);e=zeros(numel(c.ix),1);e(1)=1;z(c.ix)=c.C\(level*c.rad*e);z(7:9)=[px;py;4];z(10:11)=sp*[cos(dir);sin(dir)];x=unchart47(z,zeros(3,1),P,dyn);[ok,N,b,s,mar]=ray_member50(x,c,P,env);tested=tested+1;accepted=accepted+ok;
   if ok&&rep<18
    off=[(P.m+P.mL)*P.gravity;0;0;0];if dyn,off(1)=0;end;nom=off+[.001;.0001;-.0002;0];
    for k=1:8
     t0=tic;[u,fr]=ray_input50(x,c,P,nom);gated=false;res=NaN;if dt
      [gated,res]=ray_hold50(x,nom,c,P,H,env,N,b);gate=gate+1;if gated,u=nom;fr=1;nominal=nominal+1;end
      fun=@(t,y)actual43(t,y,u,P,dyn);
     else,[u,fr,gated]=ct_select50(x,c,P,nom,N,b,G);gate=gate+1;nominal=nominal+gated;fun=@(t,y)ct_rhs50(t,y,c,P,nom,N,b,G);end;ms=1000*toc(t0);maxms=max(maxms,ms);
     [~,Y]=ode45(fun,linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));ph=inf;
     for l=1:size(Y,1),xx=Y(l,:)';uu=u;if ~dt,uu=ct_select50(xx,c,P,nom,N,b,G);end;T=uu(1);if dyn,T=xx(20);end;ph=min(ph,phys48(xx,zeros(6,1),[T T],uu(2:4),zeros(3,1),P,env,zeros(3,1),0));end
     x=Y(end,:)';zz=chart47(x,zeros(3,1),P,dyn);sn=norm(c.C*zz(c.ix));[~,vv,gg]=ray_rows50(x(8:10),x(11:13),sn,N,b,c,P,G);rr=sn/c.rad;mr=min([vv;gg]);minphys=min(minphys,ph);maxratio=max(maxratio,rr);minres=min(minres,mr);bad=bad||ph<-1e-8||rr>1+1e-5||mr<-1e-9;
     audit(end+1,:)={dt,dyn,rep+1,k,rr,ph,mr,fr,gated,res,norm(x(11:12)),ms};
    end;rep=rep+1;
   end
  end,end,end,end,end
 end
 rows(end+1,:)={dt,dyn,c.valid,c.rad,c.rate,c.D,c.V,tested,accepted,rep*8,minphys,maxratio,nominal,gate,maxms};
end,end
r=struct('passed',~bad&&cnt==4,'scope','Autonomous full-model sufficient controlled invariant set: internal-state contraction + per-obstacle common-input ray supports, all parts, ground, attitude, thrust, torque, positive tension. No target trajectory/time/phase; free horizontal position and velocity. CT uses exact affine fixed-plane CBF rows with candidate cap and line selector; DT optional nominal input passes only certified whole-hold plus endpoint gate. Finite normal bank, small internal radius, all yaw torques, real-arithmetic proof; NOT maximal kernel or guaranteed avoidance from head-on states.','cases',cell2table(rows,'VariableNames',{'DT','D2T','Certified','InternalRadius','RateOrRho','VerticalReserve','HorizontalVelocityReserve','States','Members','Cycles','MinPhysical','MaxInternalRatio','NominalAccepted','NominalAttempts','MaxSelectMs'}),'audit',cell2table(audit,'VariableNames',{'DT','D2T','Trial','Step','InternalRatio','Physical','FixedNormalMargin','NominalFraction','NominalGate','GateReserve','HorizontalSpeed','SelectMs'}));
end

function r=vertical_viability50(P,H)
% Exact vertical RAW slice, ground + upper plane, fixed q,b3; tau=0.
% Compare maximal CT/DT interval kernels (within this slice) with stopping
% policy and phase-free minimum modification. Acceleration bounds include tension.
M=P.m+P.mL;g=P.gravity;amin=.05/P.mL-g;amax=20/M-g;L=1;U=5;rows=cell(0,12);bad=false;
for p=linspace(L,U,41),for v=linspace(-5,5,41)
 ctlo=max(0,-v)^2/(2*amax);cthi=max(0,v)^2/(-2*amin);ct=p-L>=ctlo-1e-12&&U-p>=cthi-1e-12;
 % With sampling, bang brake to rest using a final partial acceleration.
 % Minimum peak excursion occurs under maximal opposite acceleration;
 % the final hold may reverse. Sufficient stop-without-reversal policy.
 a=amax;if v>0,a=-amin;end;w=abs(v);n=floor(w/(a*H));remv=w-n*a*H;ds=n*H*w-.5*a*(n*H)^2+.5*H*remv;
 dt=(v<=0&&p-L>=ds-1e-12)||(v>=0&&U-p>=ds-1e-12);
 if dt&&~ct,bad=true;end
 rows(end+1,:)={p,v,ct,dt,ctlo,cthi,ds,p-L,U-p,amin,amax,H};
end,end
r=struct('passed',~bad,'scope','Exact maximal continuous viability kernel on upright vertical RAW invariant slice with lower/upper position bounds and constant acceleration bounds. DT no-reversal braking subset (NOT maximal DT); positive tension included. Analytic benchmark only, not horizontal or full-system kernel.','cases',cell2table(rows,'VariableNames',{'Z','Vz','CTMember','DTSufficientMember','CTLowerStop','CTUpperStop','DTStop','LowerGap','UpperGap','MinAcceleration','MaxAcceleration','H'}));
end

function r=translated_avoidance50(P,H)
% Galilean lifting of certified routes, without moving the obstacles.
% A continuum of initial p and horizontal v; route phase is a certificate
% parameter, not a required HLC target. CT exact center family; DT thick
% family of translated certified funnels. No guarantee for arbitrary states.
rows=cell(0,12);audit=cell(0,8);bad=false;cnt=0;
for dt=[false true],for dyn=[false true]
 sc=3;sp=1;b=bank49(P,H,sc,sp);rp=0;rv=0;geom=-inf;tail=-inf;status='NO_CT_PATH';cert=false;steps=0;maxerr=NaN;minphys=NaN;tm=tic;
 if b.valid
  if ~dt
   [cb,~]=partition48(b.C,b.V,7);geom=inf;valid=true;
   for j=1:numel(cb),[m,g]=cell47(cb{j},0,1,1,[1;0;0],zeros(3,1),1,P,b.env);if m<0,valid=false;break;end;geom=min(geom,min(g(7:10)));end
   tail=b.tail;fwd=b.fwd;cert=valid&&geom>0&&tail>0;status='CT_CENTER_FAMILY';
  else
   et=b.et;et.b=et.b-et.n'*(b.w*b.Tf);c=local_design47(P,H,dyn,true,et,b.p);status='CORE_REJECT';
   if c.valid
    [U,x,~,~,yes]=shoot48(b.C,b.V,b.Tf,b.w,P,H,dyn,c);status='SHOOT_REJECT';if yes
     dom=1e-4;cap=5*dom*ones(4,1);if dyn,cap(1)=100*dom;end;[a,status]=compile48(x,U,c,P,H,dyn,b.env,b.w,dom,cap,max(12,ceil(H/.001)));cert=a.valid;
     if cert,geom=a.phys;tail=c.ph;fwd=a.minForward;end
    end
   end
  end
  if cert
   % Reserve 50% of every geometry lower bound, and positive terminal rate.
   budget=.5*min(geom,tail);rp=.5*budget;rv=min([.5*budget/b.Tf,.25*norm(b.w),.5*fwd]);cert=rp>0&&rv>0&&all(b.et.n(3,:)==[1 0]);
   if cert
    cnt=cnt+1;maxerr=0;minphys=inf;
    for k=1:4
     aa=rp*[cos(k*pi/2);sin(k*pi/2);0];bb=rv*[cos(k*pi/2+.3);sin(k*pi/2+.3);0];
     if ~dt
      for s=[0 .25 .5 .75 1]
       [x,u,ud]=point48(b.C,b.V,s,P);if dyn,u=ud;else,x=x(1:19);end;t=s*b.Tf;y=x;y(8:10)=y(8:10)+aa+bb*t;y(11:13)=y(11:13)+bb;dx=actual43(t,x,u,P,dyn);dy=actual43(t,y,u,P,dyn);dx(8:10)=dx(8:10)+bb;er=norm(dx-dy,inf);T=u(1);if dyn,T=y(20);end;ph=phys48(y,zeros(6,1),[T T],u(2:4),zeros(3,1),P,b.env,zeros(3,1),0);maxerr=max(maxerr,er);minphys=min(minphys,ph);bad=bad||er>1e-9||ph<-1e-8;steps=steps+1;
      end
     else
      % Exact symmetry: same held input, compare actual ODE end on selected holds.
      for j=unique([1 ceil(a.N/2) a.N])
       t=(j-1)*H;xx=a.X(:,j);xx(8:10)=xx(8:10)+b.w*t;xx(11:13)=xx(11:13)+b.w;y=xx;y(8:10)=y(8:10)+aa+bb*t;y(11:13)=y(11:13)+bb;u=a.U(:,j);
       [~,X]=ode45(@(t,z)actual43(t,z,u,P,dyn),[0 H],xx,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,Y]=ode45(@(t,z)actual43(t,z,u,P,dyn),linspace(0,H,5),y,odeset('RelTol',1e-11,'AbsTol',1e-13));z=X(end,:)';z(8:10)=z(8:10)+aa+bb*(t+H);z(11:13)=z(11:13)+bb;er=norm(z-Y(end,:)',inf);ph=inf;
       for l=1:size(Y,1),yy=Y(l,:)';T=u(1);if dyn,T=yy(20);end;ph=min(ph,phys48(yy,zeros(6,1),[T T],u(2:4),zeros(3,1),P,b.env,zeros(3,1),0));end
       maxerr=max(maxerr,er);minphys=min(minphys,ph);bad=bad||er>1e-8||ph<-1e-8;steps=steps+1;
      end
     end
     audit(end+1,:)={dt,dyn,k,norm(aa),norm(bb),budget,norm(b.w+bb),minphys};
    end
   end
  end
 end
 rows(end+1,:)={dt,dyn,cert,status,rp,rv,geom,tail,steps,maxerr,minphys,1000*toc(tm)};
end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact horizontal translation/velocity symmetry, fixed world spheres and ground. Certified CT center family or translated DT robust funnel; finite maneuver plus moving terminal, sufficient geometric reserve, all physical constraints unchanged. No fixed HLC reference, but retained certificate phase and small transverse internal radius. No online route generation or general 3D guarantee.','cases',cell2table(rows,'VariableNames',{'DT','D2T','Certified','Status','HorizontalPositionDiskRadius','HorizontalVelocityDiskRadius','BaseGeomReserve','TerminalReserve','AuditSteps','SymmetryError','MinSamplePhysical','OfflineMs'}),'audit',cell2table(audit,'VariableNames',{'DT','D2T','Trial','ShiftNorm','VelocityShiftNorm','GeometryBudget','TerminalSpeed','MinSamplePhysical'}));
end

function y=ct_rows50(x,u,c,P,N,b,G,s,z)
% Exact affine-in-real-input boundary derivatives for fixed supporting planes.
dx=actual43(0,x,u,P,c.dyn);dz=[dx(2:4);dx(5:7);dx(8:10);dx(11:13);dx(14:15);dx(17:18)];if c.dyn,dz=[dz;dx(20:21)];end
sd=(c.C*z)'*(c.C*dz(c.ix))/s;[~,bv,bp]=ray_rows50(x(8:10),x(11:13),s,N,b,c,P,G);nh=vecnorm(N(1:2,:),2,1)';kz=abs(N(3,:))'*c.D+c.Qbuf;
y=[-sd+2*(c.rad-s);N(1:2,:)'*dx(11:12)-nh*c.V*sd+2*bv;N'*dx(8:10)-kz*sd+2*bp];
if ~c.dyn,[~,a]=CBF_COMMON_MODEL(x,u,P);q=x(14:16);y=[y;P.mL/(P.m+P.mL)*(P.m*P.cableL*norm(a.pTdot)^2-u(1)*q'*a.b3)-.05];end
end
function [u,frac,full]=ct_select50(x,c,P,nom,N,b,G)
% Line minimum correction in the tested direction, not a full-box QP.
% The O(s) normalized candidate cap ensures continuity at s=0. At s>0
% exact CBF rows may admit inputs beyond the conservative witness ball.
z=chart47(x,zeros(3,1),P,c.dyn);z=z(c.ix);s=norm(c.C*z);off=[(P.m+P.mL)*P.gravity;0;0;0];lo=[0;-1;-1;-1];hi=[20;1;1;1];if c.dyn,off(1)=0;lo(1)=-1000;hi(1)=1000;end;u=off+c.K*z;frac=0;full=false;if s<=0,full=norm(u-nom,inf)==0;return;end
w=c.S\(nom-u);cap=max(1,100*c.eps)*s;test=min(hi,max(lo,u+c.S*(min(1,cap/max(norm(w),realmin))*w)));r0=ct_rows50(x,u,c,P,N,b,G,s,z);r1=ct_rows50(x,test,c,P,N,b,G,s,z);if any(r0<0),return;end
f=1;for j=1:numel(r0),if r1(j)<0,f=min(f,max(0,r0(j))/(max(0,r0(j))-r1(j)));end,end
u=u+f*(test-u);frac=f*min(1,cap/max(norm(w),realmin));full=norm(u-nom,inf)<=1e-12;
end
function dx=ct_rhs50(t,x,c,P,nom,N,b,G)
u=ct_select50(x,c,P,nom,N,b,G);dx=actual43(t,x,u,P,c.dyn);
end

% REV051: physical viability, no required reference path or continuous contraction.
function d=stop51(v,a)
d=max(v,0)^2/(2*a);
end
function [m,ph]=vertical_gate51(z,v,a,H,al,au,L,U)
% exact all-hold extrema and maximal CT terminal membership.
p=[z,z+v*H+.5*a*H^2];if a~=0,t=-v/a;if t>0&&t<H,p(end+1)=z+v*t+.5*a*t^2;end,end
ph=min([min(p)-L,U-max(p)]);z1=p(2);v1=v+a*H;
m=min([ph,z1-L-stop51(-v1,au),U-z1-stop51(v1,-al)]);
end
function [lo,hi]=vertical_actions51(z,v,H,al,au,L,U)
% lower-wall safety is monotone increasing in a; upper-wall decreasing.
if lower51(z,v,au,H,au,L)<-1e-10||upper51(z,v,al,H,al,U)<-1e-10,lo=inf;hi=-inf;return;end
lo=al;hi=au;
if lower51(z,v,al,H,au,L)<0
 l=al;r=au;for j=1:55,m=(l+r)/2;if lower51(z,v,m,H,au,L)>=0,r=m;else,l=m;end,end;lo=r;
end
if upper51(z,v,au,H,al,U)<0
 l=al;r=au;for j=1:55,m=(l+r)/2;if upper51(z,v,m,H,al,U)>=0,l=m;else,r=m;end,end;hi=l;
end
end
function m=lower51(z,v,a,H,au,L)
p=[z,z+v*H+.5*a*H^2];if a>0,t=-v/a;if t>0&&t<H,p(end+1)=z+v*t+.5*a*t^2;end,end;m=min(min(p)-L,p(2)-L-stop51(-v-a*H,au));
end
function m=upper51(z,v,a,H,al,U)
m=lower51(-z,-v,-a,H,-al,-U);
end
function r=viability_boundary51(P,H)
M=P.m+P.mL;al=.05/P.mL-P.gravity;au=20/M-P.gravity;L=1;U=5;
% Sufficient slab-width condition: see THEORY. Includes reversal during a hold.
widthReq=max([au*H^2+(au*H)^2/(-2*al),-al*H^2+(-al*H)^2/(2*au)]);
rows=cell(0,14);bad=U-L<=widthReq;nc=0;
for h=unique([.005 H .05 .1]),for v=linspace(-5,5,81)
 widthReq=max([au*h^2+(au*h)^2/(-2*al),-al*h^2+(-al*h)^2/(2*au)]);bad=bad||U-L<=widthReq;
 a=au;if v>0,a=-al;end;w=abs(v);n=floor(w/(a*h));remv=w-n*a*h;ct=w^2/(2*a);old=n*h*w-.5*a*(n*h)^2+.5*h*remv;
 for off=[-1e-5 0 .25*(old-ct) .75*(old-ct) 1e-4 .01]
  z=L+ct+off;if v>0,z=U-ct-off;end
  mem=min(z-L-stop51(-v,au),U-z-stop51(v,-al));ctOK=mem>=-1e-12;oldOK=ctOK&&off>=old-ct-1e-12;lo=NaN;hi=NaN;res=NaN;u=NaN;yes=false;frac=NaN;cbfOK=false;
  if ctOK
   [lo,hi]=vertical_actions51(z,v,h,al,au,L,U);yes=lo<=hi+1e-9;
   if yes
    nom=0;u=min(hi,max(lo,nom));if lo>hi,u=(lo+hi)/2;end;[res,~]=vertical_gate51(z,v,u,h,al,au,L,U);frac=hi-lo;nc=nc+1;bad=bad||res<-1e-8;
   else,bad=true;end
   % CT exact CBF rows of maximal kernel, with alpha=4 B.
   bl=z-L-stop51(-v,au);bu=U-z-stop51(v,-al);cl=max(0,-v)/au;cu=-max(0,v)/(-al);lc=al;hc=au;
   if cl>0,lc=max(lc,(-v-4*bl)/cl);elseif v+4*bl<-1e-10,lc=inf;end
   if cu<0,hc=min(hc,(v-4*bu)/cu);elseif -v+4*bu<-1e-10,hc=-inf;end
   cbfOK=lc<=hc+1e-9;bad=bad||~cbfOK;
  end
  rows(end+1,:)={h,z,v,off,ctOK,oldOK,yes,lo,hi,u,res,frac,cbfOK,widthReq}; %#ok<AGROW>
 end
end,end
r=struct('passed',~bad&&nc>0,'scope','Exact maximal CT and DT RAW viability kernel on upright taut vertical slab under proved width condition (within-slice only). DT allows within-hold reversal, full scalar input interval, whole-hold extrema; CT exact boundary CBF rows. Boundary-focused tests, not general 3D.','cases',cell2table(rows,'VariableNames',{'H','Z','Vz','CTBoundaryOffset','CTMember','OldNoReversalMember','ExactDTActionExists','AccelLo','AccelHi','SelectedAccel','DTReserve','ActionWidth','CTCBFExists','WidthCondition'}));
end

function [p,v,e,T,Td,ok]=axial_state51(x,P,dyn)
% No physical coordinate is discarded: exact invariant upright body slice.
M=P.m+P.mL;ell=P.m*P.cableL/M;I=P.m*P.cableL;q=x(14:16);qd=cross(x(17:19),q);R=rot44(x(1:4));p=x(8:10)-ell*q;v=x(11:13)-ell*qd;T=M*P.gravity;Td=0;if dyn,T=x(20);Td=x(21);end
ok=norm(R(:,3)-[0;0;1])<1e-10&&norm(x(5:6))<1e-10&&abs(norm(q)-1)<1e-9&&abs(q'*x(17:19))<1e-9&&T>0;e=inf;if T>0,e=1+q(3)+I*dot(qd,qd)/(2*T);end
end
function d=dist_interval51(z,l,h)
d=max([l-z,0,z-h]);
end
function g=axial_geom51(p0,p1,zlo,zhi,e,P,env,ray)
% Anisotropic whole-part envelope, not COM-as-collision-point. Horizontal
% segment (or ray) x vertical interval, enlarged by exact cable energy cone.
M=P.m+P.mL;ell=P.m*P.cableL/M;L=P.cableL;G=env.G;
if e<0||e>.5,g=-inf(3,1);return;end
s=sqrt(max(0,2*e-e^2));rh=[ell,L-ell,max(ell,L-ell)]*s;
l=[zlo-ell,zlo+(L-ell)*(1-e),zlo-ell];h=[zhi-ell*(1-e),zhi+L-ell,zhi+L-ell];rad=[G.loadSafetyRadius,G.droneSafetyRadius,G.cableSafetyRadius];g=(l-rad)';
d=p1(1:2)-p0(1:2);dd=d'*d;
for j=1:numel(env.spheres)
 o=env.spheres(j);r=o.center(1:2)-p0(1:2);t=0;if dd>0,t=max(0,r'*d/dd);if ~ray,t=min(1,t);end,end;dh=norm(r-t*d);
 for k=1:3
  dg=hypot(max(0,dh-rh(k)),dist_interval51(o.center(3),l(k),h(k)));
  if isfield(env,'planarX')&&env.planarX
   % q_x=qdot_x=0 and COM y velocity zero: exact planar invariant slice.
   xl=min(p0(1),p1(1));xh=max(p0(1),p1(1));if ray,xh=inf;end
   ds=norm([dist_interval51(o.center(1),xl,xh);max(0,abs(o.center(2)-p0(2))-rh(k));dist_interval51(o.center(3),l(k),h(k))]);dg=max(dg,ds);
  end
  g(k)=min(g(k),dg-o.params.radius-rad(k));
 end
end
end
function [lo,hi]=poly_range51(c,h)
% Bernstein coefficients on [0,h], ascending powers, exact real arithmetic.
n=numel(c)-1;b=zeros(1,n+1);for j=0:n,for k=0:j,b(j+1)=b(j+1)+c(k+1)*h^k*nchoosek(j,k)/nchoosek(n,k);end,end;lo=min(b);hi=max(b);
end
function [p,v,e,T,Td,g,ok,fwd]=axial_step51(p,v,e,T,Td,u,h,P,dyn,env)
% Exactly integrate COM translation; cable energy bound does not depend on
% oscillation phase. RAW thrust jumps and D2T continuous quadratic thrust.
M=P.m+P.mL;I=P.m*P.cableL;ell=I/M;mg=M*P.gravity;g=-inf(7,1);ok=false;fwd=-inf;
if dyn,nu=u;else,if u<=0,return;end;e=e*max(1,T/u);T=u;Td=0;nu=0;end
tt=[0 h];if nu~=0,z=-Td/nu;if z>0&&z<h,tt=[0 z h];end,end
Tv=T+Td*tt+.5*nu*tt.^2;tl=min(Tv);th=max(Tv);if tl<=0||th>20+1e-10||abs(nu)>1000+1e-10,return;end
% Integrate only negative logarithmic thrust variation. Rising thrust
% does not increase normalized energy. Split exactly at the turning point.
fac=1;for ii=1:numel(Tv)-1,fac=fac*max(1,Tv(ii)/Tv(ii+1));end;eb=e*fac;a=(T-mg)/M;j=Td/M;k=nu/M;coef=[p(3),v(3),a/2,j/6,k/24];[zl,zh]=poly_range51(coef,h);
p1=p+h*v;p1(3)=sum(coef.*h.^(0:4));v1=v;v1(3)=v(3)+a*h+j*h^2/2+k*h^3/6;
g=[axial_geom51(p,p1,zl,zh,eb,P,env,false);.5-eb;P.mL/M*tl*(1-eb)-.05;tl;20-th];fwd=norm(v(1:2))-ell*sqrt(max(0,2*th*eb/I));if isfield(env,'planarX')&&env.planarX,fwd=v(1);end
T=T+Td*h+nu*h^2/2;Td=Td+nu*h;p=p1;v=v1;e=eb;ok=min(g)>=0;
end
function [g,fwd]=axial_tail51(p,v,e,T,P,env)
M=P.m+P.mL;I=P.m*P.cableL;ell=I/M;mg=M*P.gravity;e=e*max(1,T/mg);
g=[axial_geom51(p,p+[v(1:2);0],p(3),p(3),e,P,env,true);.5-e;P.mL*P.gravity*(1-e)-.05;mg;20-mg];fwd=norm(v(1:2))-ell*sqrt(max(0,2*mg*e/I));if isfield(env,'planarX')&&env.planarX,fwd=v(1);end
end
function [U,good]=axial_controls51(p,v,T,Td,zf,d,P,dyn)
% Exact endpoint solution in vertical double/fourfold integrator; no
% approximation of the original model on the upright slice.
M=P.m+P.mL;mg=M*P.gravity;if dyn,n=4;y=[p(3);v(3);(T-mg)/M;Td/M];target=[zf;0;0;0];else,n=2;y=[p(3);v(3)];target=[zf;0];end
A=diag(ones(n-1,1),1);b=zeros(n,1);b(n)=1;F=expm([A b;zeros(1,n+1)]*d);Ad=F(1:n,1:n);Bd=F(1:n,n+1);K=zeros(n);for i=1:n,K(:,i)=Ad^(n-i)*Bd;end
w=K\(target-Ad^n*y);if dyn,U=M*w;good=all(abs(U)<=1000);else,U=mg+M*w;good=all(U>0&U<=20);end
end
function [ok,g,fwd,p,v,e,T,Td]=axial_cert51(p,v,e,T,Td,U,D,P,dyn,env)
g=inf(7,1);fwd=inf;ok=false;
for j=1:numel(U)
 % Subdivide proof intervals, not the input law. H-aligned action lengths
 % remain the actual sample holds in DT; input can change each next hold.
 n=max(1,ceil(D(j)/.20));h=D(j)/n;
 for k=1:n
  [p,v,e,T,Td,gg,yes,fw]=axial_step51(p,v,e,T,Td,U(j),h,P,dyn,env);g=min(g,gg);fwd=min(fwd,fw);if ~yes,return;end
 end
end
% Analytically zero terminal vertical states from exact linear solve.
% Roundoff residual logged/checked, not a validated terminal equality.
mg=(P.m+P.mL)*P.gravity;if abs(v(3))>1e-7||(dyn&&(abs(T-mg)>1e-7||abs(Td)>1e-7)),return;end
[gg,fw]=axial_tail51(p,v,e,T,P,env);g=min(g,gg);fwd=min(fwd,fw);ok=min(g)>=0;
end
function b=axial_bank51(p,v,e,T,Td,P,H,dyn,dt,env,nom)
% State-based finite search for a witness to the backward reachable union.
% No reference clock/path and no constraint on tracking the chosen witness.
% A finite search is incomplete; if it fails, do not infer impossibility.
b=struct('ok',false,'U',[],'D',[],'g',-inf(7,1),'fwd',-inf,'cost',inf,'count',0,'tried',0,'target',NaN);base=p(3);tar=base+[0 -1.2 1.2 -2 2 -3.2 3.2];
% Allow terminal horizontal ray at several altitudes; include no maneuver.
if v(3)==0&&(~dyn||(T==(P.m+P.mL)*P.gravity&&Td==0))
 [g,fw]=axial_tail51(p,v,e,T,P,env);if min(g)>=0&&fw>0,off=(P.m+P.mL)*P.gravity;if dyn,off=0;end;b.ok=true;b.U=off;b.D=H;b.g=g;b.fwd=fw;b.cost=abs(off-nom);b.count=1;b.target=base;end
end
for d=[.45 .7 1 1.4 2 2.8 4]
 if dt,dd=max(H,round(d/H)*H);else,dd=d;end
 for zf=tar
  [U,good]=axial_controls51(p,v,T,Td,zf,dd,P,dyn);b.tried=b.tried+1;if ~good,continue;end;D=dd*ones(size(U));
  [ok,g,fw]=axial_cert51(p,v,e,T,Td,U,D,P,dyn,env);if ~ok||fw<=0,continue;end;b.count=b.count+1;
  cost=abs(U(1)-nom);if ~b.ok||cost<b.cost-1e-10||(abs(cost-b.cost)<1e-10&&min(g)>min(b.g))
   b.ok=true;b.U=U;b.D=D;b.g=g;b.fwd=fw;b.cost=cost;b.target=zf;
  end
 end
end
end
function r=internal_motion_domain51(P,H)
% Exact nonzero cable oscillation terminal, no contraction and no fixed path.
G=CBF_COMMON_GEOMETRY(P);env=struct('G',G,'spheres',[obs([4;0;4],.35),obs([4;0;6],.35)]);rows=cell(0,13);bad=false;mg=(P.m+P.mL)*P.gravity;
for dyn=[false true],for dt=[false true],for th=[0 10 25 40 55],for rate=[0 .35 .7]
 x=hover(P);x(8:10)=[6;0;4];x(14:16)=[sind(th);0;-cosd(th)];x(17:19)=[0;rate;0];q=x(14:16);x(11:13)=[1;0;0]+P.m*P.cableL/(P.m+P.mL)*cross(x(17:19),q);if dyn,x=[x;mg;0];end
 [p,v,e,T,~,good]=axial_state51(x,P,dyn);[g,fw]=axial_tail51(p,v,e,T,P,env);member=good&&min(g)>=0;done=0;err=NaN;ph=NaN;endth=NaN;
 if member
  off=mg;if dyn,off=0;end;u=[off;0;0;0];err=0;ph=inf;
  for j=1:8
   [~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));
   for k=1:size(Y,1),yy=Y(k,:)';[~,~,ee]=axial_state51(yy,P,dyn);err=max(err,abs(ee-e));ph=min(ph,phys48(yy,zeros(6,1),[mg mg],zeros(3,1),zeros(3,1),P,env,zeros(3,1),0));end
   x=Y(end,:)';done=done+1;
  end
  endth=acosd(max(-1,min(1,-x(16))));bad=bad||err>1e-8||ph<-1e-8;
 end
 rows(end+1,:)={dt,dyn,th,rate,e,member,fw,min(g),done,err,ph,endth,H}; %#ok<AGROW>
end,end,end,end
r=struct('passed',~bad&&any(cell2mat(rows(:,6))),'scope','Exact upright thrust-axis invariant manifold, arbitrary cable azimuth/phase and bounded nonzero swing energy; constant mg, zero body torques; full shapes + ground + tension, horizontal ray. CT and DT identical witness. No general tilt recovery/open full-dimensional set. Load forward-speed lower bound recorded separately.','cases',cell2table(rows,'VariableNames',{'DT','D2T','InitialCableDeg','CableRate','Energy','Member','ForwardLower','JointMargin','Cycles','EnergyError','MinSamplePhysical','FinalCableDeg','H'}));
end
function r=head_on_viability51(P,H)
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,21);audit=cell(0,9);bad=false;count=0;
for dt=[false true],for dyn=[false true]
 cOld=ray_design50(P,H,dyn,dt);
 for gap=[1.5 2.5 4],for sp=[.5 1 1.5],for th=[0 10]
 % Fixed obstacle for each gap; load obstacle and two-height obstacle at 4m.
 env=struct('G',G,'spheres',obs([gap;0;4],.35));if gap==4,env.spheres=[env.spheres,obs([gap;0;5.8],.35)];end
 x=hover(P);x(8:10)=[0;0;4];x(14:16)=[0;sind(th);-cosd(th)];x(11:13)=[sp;0;0];if dyn,x=[x;mg;0];end
 [p,v,e,T,Td,good]=axial_state51(x,P,dyn);off=mg;if dyn,off=0;end;tm=tic;b=axial_bank51(p,v,e,T,Td,P,H,dyn,dt,env,off);ms=1000*toc(tm);old=ray_member50(x,cOld,P,env);steps=0;ph=NaN;err=NaN;tail=NaN;endvel=NaN;
 if b.ok&&good
  count=count+1;xx=x;ph=inf;err=0;tt=0;
  % Independent ODE audit of each actual segment; DT split at H.
  for j=1:numel(b.U)
   n=1;if dt,n=round(b.D(j)/H);end;h=b.D(j)/n;
   for k=1:n
    u=[b.U(j);0;0;0];[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,h,max(5,ceil(h/.025)+1)),xx,odeset('RelTol',1e-10,'AbsTol',1e-12));
    for m=1:size(Y,1),yy=Y(m,:)';Tv=u(1);if dyn,Tv=yy(20);end;ph=min(ph,phys48(yy,zeros(6,1),[Tv Tv],zeros(3,1),zeros(3,1),P,env,zeros(3,1),0));end
    xx=Y(end,:)';tt=tt+h;steps=steps+1;
   end
  end
  [pp,vv,ee,TT,TD]=axial_state51(xx,P,dyn);err=max([abs(vv(3)),abs(pp(3)-b.target)]);if dyn,err=max([err abs(TT-mg) abs(TD)]);end;[gg,~]=axial_tail51(pp,vv,ee,TT,P,env);tail=min(gg);endvel=norm(vv(1:2));bad=bad||err>1e-7||ph<-1e-7||tail<-1e-7||abs(endvel-sp)>1e-7;
  audit(end+1,:)={dt,dyn,gap,sp,th,tt,err,ph,tail}; %#ok<AGROW>
 end
 rows(end+1,:)={dt,dyn,gap,sp,th,old,b.ok,b.count,b.tried,b.target,b.cost,min(b.g),b.g(1),b.g(2),b.g(3),b.g(4),b.g(5),b.fwd,steps,ms,err}; %#ok<AGROW>
end,end,end,end,end
r=struct('passed',~bad&&count>0,'scope','State-based backward-reachable union to exact upright oscillatory flight ray, with CT piecewise thrust/nu and DT H-aligned holds. Complete future witness certified by exact COM translation and cable energy, all parts; positive LOAD forward-speed bound required. No preassigned HLC path. Restricted upright axis (not general 3D), finite candidate search incomplete and offline timing, not global QP. Altitude may change; rejoin not required for safety.','cases',cell2table(rows,'VariableNames',{'DT','D2T','CenterGap','Speed','CableDeg','OldRayMember','Certified','AcceptedCandidates','Tried','TerminalCOMZ','FirstInputDeviation','JointMargin','LoadClearance','DroneClearance','CableClearance','CableEnergyMargin','TensionMargin','ForwardLower','ODEHolds','SearchMs','EndError'}),'audit',cell2table(audit,'VariableNames',{'DT','D2T','Gap','Speed','CableDeg','Duration','EndError','MinSamplePhysical','TailMargin'}));
end
function r=safe_action_domain51(P,H)
% Prefix action can be ANY scalar in bounds, followed by a certified suffix.
% Finite full-range grid: rejection is unknown, not infeasible. A retained
% suffix provides recursive feasibility; do not impose tracking of its center.
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,14);audit=cell(0,10);bad=false;count=0;
for dyn=[false true],for gap=[2.5 4],for sp=[.5 1]
 env=struct('G',G,'spheres',obs([gap;0;4],.35));x=hover(P);x(8:10)=[0;0;4];x(11:13)=[sp;0;0];if dyn,x=[x;mg;0];end
 [p,v,e,T,Td]=axial_state51(x,P,dyn);nom=mg+1;grid=unique([linspace(.05*(P.m+P.mL)/P.mL,20,17),mg,nom]);if dyn,nom=20;grid=unique([linspace(-1000,1000,17),0,nom]);end
 tm=tic;initial=axial_bank51(p,v,e,T,Td,P,H,dyn,true,env,nom);if initial.ok,grid=unique([grid,initial.U(1)]);end
 nOK=0;nomOK=false;mincost=inf;chosen=NaN;best=[];prems=0;retained=false;
 for u=grid
  t=tic;[pp,vv,ee,TT,TD,g,ok,fw]=axial_step51(p,v,e,T,Td,u,H,P,dyn,env);suffix=struct('ok',false,'g',-inf(7,1));
  if ok&&fw>0,suffix=axial_bank51(pp,vv,ee,TT,TD,P,H,dyn,true,env,nom);end
  yes=ok&&fw>0&&suffix.ok;ms=1000*toc(t);prems=max(prems,ms);nOK=nOK+yes;nomOK=nomOK||(yes&&u==nom);
  if yes&&abs(u-nom)<mincost,mincost=abs(u-nom);chosen=u;best=suffix;end
  audit(end+1,:)={dyn,gap,sp,u,ok,yes,min(g),min(suffix.g),abs(u-nom),ms}; %#ok<AGROW>
 end
 % Original sequence remains a witness, even if finite re-search misses it.
 if initial.ok&&abs(initial.U(1)-nom)<mincost
  chosen=initial.U(1);mincost=abs(chosen-nom);best=initial;retained=true;best.D(1)=best.D(1)-H;
  if best.D(1)<=1e-12,best.D(1)=[];best.U(1)=[];end
 end
 done=0;ph=NaN;fw=NaN;if isfinite(chosen)
  count=count+1;[pp,vv,ee,TT,TD,g,ok,fw]=axial_step51(p,v,e,T,Td,chosen,H,P,dyn,env);bad=bad||~ok;ph=min(g);done=1;
  if ~isempty(best)
   if retained,ok2=initial.ok;g2=initial.g;f2=initial.fwd;else,[ok2,g2,f2]=axial_cert51(pp,vv,ee,TT,TD,best.U,best.D,P,dyn,env);end
   bad=bad||~ok2;ph=min(ph,min(g2));fw=min(fw,f2);done=done+round(sum(best.D)/H);
  end
 end
 rows(end+1,:)={dyn,gap,sp,initial.ok,numel(grid),nOK,nom,nomOK,chosen,mincost,ph,fw,done,1000*toc(tm)}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&count>0,'scope','Full scalar physical input range sampled on upright slice, independently certified prefix plus re-searched suffix to joint invariant terminal. Minimum correction among certified sampled actions and retained witness; not global optimum, no assumption that online search meets H. Rejection is unknown. No arbitrary torque permission on this slice.','cases',cell2table(rows,'VariableNames',{'D2T','Gap','Speed','InitialCertified','ActionsTested','ActionsCertified','Nominal','NominalPassed','Selected','Correction','JointBound','ForwardLower','CertificateHolds','SearchMs'}),'audit',cell2table(audit,'VariableNames',{'D2T','Gap','Speed','Action','PrefixSafe','CompleteCertified','PrefixMargin','SuffixMargin','Correction','SearchMs'}));
end

function [tr,ok]=tube51(x,u,P,H,dyn,ns,r0)
% REV048 validated real-arithmetic Taylor enclosure with nonzero initial
% uncertainty (six physical blocks). Retain block errors across holds.
tr=struct('X',zeros(19,ns),'R',zeros(6,ns),'T',zeros(ns,2),'endState',x,'r',r0);ok=false;z=x(1:19);r=r0;h=H/ns;
for j=1:ns
 a=(j-1)*h;[Tr,Tdr,T0,Td0]=thrust48(x,u,dyn,a,a+h);if Tr(1)<0||Tr(2)>20,return;end
 ur=[T0;u(2:4)];dT=max(abs(Tr-T0));df=[0;0;0;dT/(P.m+P.mL);0;dT/(P.m*P.cableL)];v=blocknorm(CBF_COMMON_MODEL(z,ur,P));rr=r+h*(v+df)+1e-13;
 for it=1:20
  need=r+h*(v+df+variation(z,ur,P,rr))+1e-13;if all(rr>=need),break;end;rr=1.05*max(rr,need)+1e-13;
 end
 if any(~isfinite(rr))||max(rr)>1e3||any(rr<need),return;end
 tr.X(:,j)=z;tr.R(:,j)=rr;tr.T(j,:)=Tr;nu=0;if dyn,nu=u(1);end;w=[nu;u(2:3)];
 J0=i18jet(z,zeros(6,1),[T0 T0],[Td0 Td0],w,P,u(4));J4=i18jet(z,rr,Tr,Tdr,w,P,u(4));zn=zeros(19,1);e=zn;
 for l=1:19,cc=mean(J0{l},2);zn(l)=cc'*(h.^(0:4))';e(l)=max(abs(J4{l}(5,:)-cc(5)))*h^4;end
 if any(~isfinite(zn))||min(norm(zn(1:4)),norm(zn(14:16)))<1e-10,return;end
 A=comparison19(z,rr,[Tr(2);u(2:4)],P);r=expm(A*h)*r+blocknorm(e);zz=physical_center35(zn);r=r+blocknorm(zz-zn);z=zz;
end
tr.endState=z;tr.r=r;if dyn,tr.endState=[z;x(20)+H*x(21)+.5*H^2*u(1);x(21)+H*u(1)];end;ok=true;
end
function [yes,m]=robust_ray51(x,r,c,P,env)
% Robust terminal membership of all physical states inside the block balls.
[ok,N,b,~,~]=ray_member50(x,c,P,env);yes=false;m=-inf;if ~ok,return;end
[z,ck]=chart47(x,zeros(3,1),P,c.dyn);if ~ck||x(1)-r(1)<=0||x(16)+r(5)>=0,return;end
err=[r(1)*ones(3,1);r(2)*ones(3,1);r(3)*ones(3,1);r(4)*ones(3,1);r(5)*ones(2,1);r(6)*ones(2,1)];if c.dyn,err=[err;0;0];end
s=norm(c.C*z(c.ix))+norm(abs(c.C)*err(c.ix));[~,bv,bp]=ray_rows50(x(8:10),x(11:13),s,N,b,c,P,env.G);
bv=bv-vecnorm(N(1:2,:),2,1)'*r(4);bp=bp-r(3);m=min([c.rad-s;bv;bp]);yes=m>=0;
end
function [yes,m,terminal,x,r]=precert51(x,U,c,P,H,env,r,ns)
% General nonlinear full-state finite predecessor, arbitrary actual held
% torque axes. All holds certified; no prescribed tracking path. The
% sequence is merely a membership witness to the invariant ray kernel.
yes=false;m=inf;terminal=-inf;
for j=1:size(U,2)
 u=U(:,j);if max(abs(u(2:4)))>1|| (c.dyn&&abs(u(1))>1000),m=-inf;return;end
 [tr,ok]=tube51(x,u,P,H,c.dyn,ns,r);if ~ok,m=-inf;return;end
 for k=1:ns,m=min(m,phys48(tr.X(:,k),tr.R(:,k),tr.T(k,:),u(2:4),zeros(3,1),P,env,zeros(3,1),0));end
 if m<0,return;end;x=tr.endState;r=tr.r;
end
[yes,terminal]=robust_ray51(x,r,c,P,env);
end
function r=predecessor_expansion51(P,H)
% Generate independent current physical states by inverse flow ONLY for
% test coverage, not membership. Forward certificate must stand alone.
% Positive initial block radii certify neighborhoods (D2T T,Tdot fixed).
G=CBF_COMMON_GEOMETRY(P);env=struct('G',G,'spheres',[obs([4;0;4],.35),obs([4;0;6],.35)]);mg=(P.m+P.mL)*P.gravity;rows=cell(0,17);bad=false;cnt=0;oo=odeset('RelTol',1e-12,'AbsTol',1e-14);
for dyn=[false true]
 c=ray_design50(P,H,dyn,true);if ~c.valid,continue;end
 for depth=[1 2 4],for scale=[.05 .2 .6]
  x=hover(P);x(8:10)=[2;2;4];x(11:13)=[1;0;0];if dyn,x=[x;mg;0];end;target=x;U=zeros(4,depth);
  for j=1:depth
   off=mg;if dyn,off=0;end;U(:,j)=[off;scale*[cos(j);sin(j);.3*cos(2*j)]];if dyn,U(1,j)=scale*10*sin(j);else,U(1,j)=mg+scale*sin(j);end
  end
  for j=depth:-1:1,[~,Y]=ode45(@(t,y)-actual43(t,y,U(:,j),P,dyn),[0 H],x,oo);x=Y(end,:)';end
  x(1:19)=physical_center35(x(1:19));old=ray_member50(x,c,P,env);R=rot44(x(1:4));tilt=acosd(max(-1,min(1,R(3,3))));cable=acosd(max(-1,min(1,-x(16))));tm=tic;
  rr=1e-9*ones(6,1);[ok,m,post,y,er]=precert51(x,U,c,P,H,env,rr,max(16,ceil(H/.001)));ms=1000*toc(tm);odeErr=NaN;sample=NaN;
  if ok
   cnt=cnt+1;xx=x;sample=inf;for j=1:depth,[~,Y]=ode45(@(t,z)actual43(t,z,U(:,j),P,dyn),linspace(0,H,5),xx,oo);for k=1:size(Y,1),z=Y(k,:)';T=U(1,j);if dyn,T=z(20);end;sample=min(sample,phys48(z,zeros(6,1),[T T],U(2:4,j),zeros(3,1),P,env,zeros(3,1),0));end;xx=Y(end,:)';end
   odeErr=max(blocknorm(xx(1:19)-y(1:19))-er);bad=bad||odeErr>1e-8||sample<-1e-8;
  end
  rows(end+1,:)={dyn,depth,scale,old,ok,ok&&~old,tilt,cable,norm(x(5:7)),norm(x(17:19)),m,post,max(er),odeErr,sample,ms,norm(target(8:10)-x(8:10))}; %#ok<AGROW>
 end,end
end
r=struct('passed',~bad&&cnt>0,'scope','Full nonlinear RAW/D2T predecessor witnesses to REV050 ray core, 1/2/4 distinct held inputs, direct sphere/full cable hold enclosure, positive physical block radii (D2T thrust states fixed). Also CT admissible piecewise input, not maximal CT kernel. Inverse flow only generates test states; actual forward Taylor enclosure certifies. No global grid or arbitrary states, finite certificate not an online search.','cases',cell2table(rows,'VariableNames',{'D2T','Depth','TorqueScale','OldMember','Certified','NewMember','BodyTiltDeg','CableDeg','BodyRate','CableRate','HoldMargin','TerminalMargin','EndBlockRadius','ODEBoundExcess','MinSamplePhysical','CertMs','InitialPositionShift'}));
end

function r=recursive_joint_filter51(P,H)
% Eight on-line nominal proposals then execute a retained certified suffix
% and the nonzero-speed terminal. No enforced reference state trajectory.
% This is an exact-slice research filter, not an HLC/full-state controller.
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,15);audit=cell(0,10);bad=false;cnt=0;
for dyn=[false true],for gap=[2.5 4]
 env=struct('G',G,'spheres',obs([gap;0;4],.35));sp=1;x=hover(P);x(8:10)=[0;0;4];x(11:13)=[sp;0;0];off=mg;if dyn,x=[x;mg;0];off=0;end
 [p,v,e,T,Td]=axial_state51(x,P,dyn);b=axial_bank51(p,v,e,T,Td,P,H,dyn,true,env,off);started=b.ok;passed=false;tail=false;attempt=0;accept=0;steps=0;maxms=0;minph=NaN;minfw=NaN;enderr=NaN;fallback=0;
 if started
  cnt=cnt+1;U=b.U;D=b.D;minph=inf;minfw=inf;
  % At most 8 proposal attempts, then complete the certified plan and fly
  % far enough past the obstacle. The expensive bank is not called in tail.
  Nmax=ceil((8*H+max(16,gap+4)+2)/H);
  for k=1:Nmax
   nom=off;yes=false;ms=0;tryNom=k<=8;
   if tryNom
    attempt=attempt+1;nom=mg+.8*sin(k*.8);if dyn,nom=25*sin(k*.8);end
    tm=tic;[p,v,e,T,Td]=axial_state51(x,P,dyn);
    [pp,vv,ee,TT,TD,gg,ok,fw]=axial_step51(p,v,e,T,Td,nom,H,P,dyn,env);
    if ok&&fw>0
     b2=axial_bank51(pp,vv,ee,TT,TD,P,H,dyn,true,env,nom);
     if b2.ok,U=[nom;b2.U(:)];D=[H;b2.D(:)];yes=true;accept=accept+1;end
    end
    ms=1000*toc(tm);maxms=max(maxms,ms);fallback=fallback+~yes;
   end
   a=off;if ~isempty(U),a=U(1);D(1)=D(1)-H;if D(1)<=1e-10,U(1)=[];D(1)=[];end;else,tail=true;end
   u=[a;0;0;0];[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,5),x,odeset('RelTol',1e-11,'AbsTol',1e-13));ph=inf;fw=inf;
   for j=1:size(Y,1),z=Y(j,:)';Tv=a;if dyn,Tv=z(20);end;ph=min(ph,phys48(z,zeros(6,1),[Tv Tv],zeros(3,1),zeros(3,1),P,env,zeros(3,1),0));fw=min(fw,z(11));end
   x=Y(end,:)';steps=k;minph=min(minph,ph);minfw=min(minfw,fw);bad=bad||ph<-1e-7||fw<=0;
   if tryNom||mod(k,20)==0,audit(end+1,:)={dyn,gap,k,tryNom,nom,yes,a,ph,fw,ms};end %#ok<AGROW>
   if isempty(U)&&x(8)>gap+1.5
    [p,v,e,T,Td]=axial_state51(x,P,dyn);[g,~]=axial_tail51(p,v,e,T,P,env);enderr=abs(v(3));if dyn,enderr=max([enderr abs(T-mg) abs(Td)]);end;tail=min(g)>=-1e-7&&enderr<1e-7;passed=tail;break;
   end
  end
  bad=bad||~passed;
 end
 rows(end+1,:)={dyn,gap,started,attempt,accept,fallback,steps,passed,tail,minph,minfw,enderr,x(8),x(10),maxms}; %#ok<AGROW>
end,end
r=struct('passed',~bad&&cnt>0,'scope','DT RAW/D2T upright slice actual nonlinear replay with eight independently gated time-varying nominal proposals, retained safe suffix on rejection, then complete maneuver and fly past obstacle. Finite search timing is measured but no WCET; not every subsequent cycle replanned; not actual HLC. Recursive guarantee is existence via suffix in exact arithmetic, numerical replay is a diagnostic.','cases',cell2table(rows,'VariableNames',{'D2T','Gap','InitialCertified','NominalAttempts','NominalAccepted','RetainedFallback','Steps','PassedObstacle','TerminalCertified','MinSamplePhysical','MinSampleForward','TerminalResidual','FinalLoadX','FinalLoadZ','MaxReplanMs'}),'audit',cell2table(audit,'VariableNames',{'D2T','Gap','Step','NominalAttempt','Nominal','NominalAccepted','Selected','Physical','Forward','SelectMs'}));
end


% REV052. Exact-model relative-energy reserve, not a trajectory tube.
function r=directional_cable_energy52(P,H)
G=CBF_COMMON_GEOMETRY(P);mg=(P.m+P.mL)*P.gravity;rows=cell(0,14);bad=false;cnt=0;
for dt=[false true],for dyn=[false true],for gap=[1.5 2.5 4],for sp=[.5 1 1.5],for th=[0 10]
 env=struct('G',G,'spheres',obs([gap;0;4],.35));if gap==4,env.spheres=[env.spheres,obs([gap;0;5.8],.35)];end
 x=hover(P);x(8:10)=[0;0;4];x(14:16)=[0;sind(th);-cosd(th)];x(11:13)=[sp;0;0];if dyn,x=[x;mg;0];end
 [p,v,e,T,Td]=axial_state51(x,P,dyn);off=mg;if dyn,off=0;end
 old=axial_bank51(p,v,e,T,Td,P,H,dyn,dt,env,off);env.planarX=true;tm=tic;b=axial_bank51(p,v,e,T,Td,P,H,dyn,dt,env,off);ms=1000*toc(tm);err=NaN;ph=NaN;fw=NaN;
 if b.ok
  cnt=cnt+1;err=0;ph=inf;fw=inf;for j=1:numel(b.U)
   u=[b.U(j);0;0;0];[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,b.D(j),max(5,ceil(b.D(j)/H)+1)),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
   for k=1:size(Y,1),z=Y(k,:)';Tv=u(1);if dyn,Tv=z(20);end;ph=min(ph,phys48(z,zeros(6,1),[Tv Tv],zeros(3,1),zeros(3,1),P,env,zeros(3,1),0));err=max(err,max(abs([z(14);z(11)-sp])));fw=min(fw,z(11));end;x=Y(end,:)';
  end;bad=bad||err>1e-7||ph<-1e-7;
 end
 bad=bad||(old.ok&&~b.ok);rows(end+1,:)={dt,dyn,gap,sp,th,old.ok,b.ok,b.count,min(b.g),b.fwd,fw,err,ph,ms}; %#ok<AGROW>
end,end,end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact upright transverse invariant plane q_x=qdot_x=0, COM velocity along +x, no arbitrary azimuth tolerance. Planar rectangular swept envelope combined with original circular envelope; forward load velocity exactly COM x velocity. Same fixed scenes, real arithmetic. Not general swing phase or general 3D.','cases',cell2table(rows,'VariableNames',{'DT','D2T','Gap','Speed','CableDeg','OldCertified','Certified','Candidates','JointMargin','ForwardLower','SampleForward','PlaneError','SamplePhysical','SearchMs'}));
end

function c=design52(P,H,dyn,dt,b,T0,cap,rel)
I=P.m*P.cableL;M=P.m+P.mL;R=.018;k=min(1/H,.9/R);a=k*H;gamma=.5*(1/min(P.J)-1/max(P.J));rho=1-a+gamma*H*R*(1+a+a*a/3);
Cb=1/(k*min(P.J));if dt,Cb=(H*(1-a/2)+gamma*H^2*R*(.5+a/3+a*a/12))/min(P.J)/(1-rho);end
kap=.25/H;aa=kap*H;Mt=[1-aa+.5*aa^2,aa-aa^2;.5*aa^2,1-aa-aa^2];rhoT=max(sum(abs(diag([1 2])*Mt*diag([1 .5])),1));f=1/sqrt(2*I*T0);Ct=2*f/kap;if dt,Ct=H*f/(1-rhoT);end
Vmax=min(.8,900/kap^2);tl=T0-Vmax;th=T0+Vmax;beta=acosd(max(-1,min(1,b(3))));emax=1-cosd(rel);
c=struct('I',I,'M',M,'ell',I/M,'R',R,'k',k,'rho',rho,'Cb',Cb,'kap',kap,'rhoT',rhoT,'f',f,'Ct',Ct,'Vmax',Vmax,'T0',T0,'tl',tl,'th',th,'b',b,'cap',cap,'rel',rel,'emax',emax,'H',H,'dyn',dyn,'dt',dt,'beta',beta,'valid',rho<1&&rhoT<1&&k*R<=1&&kap^2*Vmax<=1000&&tl>0&&th<=20&&beta+cap<=40&&beta+cap+rel<=60&&P.mL/M*tl*(1-emax)>=.05,'N',[],'B',[],'A',[],'off',[]);
end
function m=state52(x,c,P)
R=rot44(x(1:4));b=R(:,3);q=x(14:16);qd=cross(x(17:19),q);l=P.J(:).*x(5:7);rr=norm(l);ang=acos(max(-1,min(1,c.b'*b)));E=max(0,1+q'*b+c.I*dot(qd,qd)/(2*c.T0));s=sqrt(E);e=0;z=0;V=0;if c.dyn,e=x(20)-c.T0;z=e+x(21)/c.kap;V=abs(e)+2*abs(z);end
p=x(8:10)-c.ell*q;v=x(11:13)-c.ell*qd;
m=struct('l',l,'r',rr,'ang',ang,'s',s,'V',V,'e',e,'z',z,'p',p,'v',v,'b',b,'qd',qd,'q',q);
end
function [off,A]=plane52(n,c,P,G)
f=cone_offset39(n,c.ell,c.b,c.cap+c.rel);g=cone_offset39(n,c.ell-P.cableL,c.b,c.cap+c.rel);off=[f-G.loadSafetyRadius;g-G.droneSafetyRadius;min(f,g)-G.cableSafetyRadius];a=cone_offset39(n,-1,c.b,c.cap);A=min(c.tl*a,c.th*a)/c.M-P.gravity*n(3);
end
function [c,ok]=choose52(x,c,P,env)
% Freeze a common reference cap and one separating direction per obstacle.
% Each plane may differ; all share the SAME input witness.
m=state52(x,c,P);N=[0;0;1];B=0;[off,A]=plane52(N,c,P,env.G);offs=off;As=A;ok=c.valid&&A>0;
if ~ok,return;end
for j=1:numel(env.spheres)
 o=env.spheres(j);r=m.p-o.center;best=-inf;bn=[];ba=[];bo=[];bb=[];
 dirs=[r,c.b,[0;0;1]];for el=-60:15:90,for az=0:15:345,dirs(:,end+1)=[cosd(el)*cosd(az);cosd(el)*sind(az);sind(el)];end,end %#ok<AGROW>
 for k=1:size(dirs,2)
  n=dirs(:,k);if norm(n)<1e-12,continue;end;n=n/norm(n);[of,a]=plane52(n,c,P,env.G);if a<=1e-9,continue;end;b=n'*o.center+o.params.radius;h=n'*m.p-b+min(of);w=n'*m.v;val=h-max(0,-w)^2/(2*a);
  if val>best,best=val;bn=n;ba=a;bo=of;bb=b;end
 end
 if isempty(bn)||best<0,ok=false;return;end;N(:,end+1)=bn;B(end+1,1)=bb;As(end+1,1)=ba;offs(:,end+1)=bo; %#ok<AGROW>
end
c.N=N;c.B=B;c.A=As;c.off=offs;
end
function [m,g,yes]=member52(x,c,P)
m=state52(x,c,P);if isempty(c.N),g=-inf(7,1);yes=false;return;end
w=c.N'*m.v;h=c.N'*m.p-c.B+min(c.off,[],1)';gp=h-max(0,-w).^2./(2*c.A);
g=[c.R-m.r;deg2rad(c.cap)-m.ang-c.Cb*m.r;sqrt(c.emax)-m.s-c.Cb*m.r/sqrt(2)-c.Ct*m.V;c.Vmax-m.V;gp];yes=c.valid&&min(g)>=0;
end
function u=witness52(m,c)
u=[c.T0;-c.k*m.l];if c.dyn,u(1)=c.kap^2*(m.e-2*m.z);end
end
function [ok,g]=gate52(m,c,P,u)
% Convex in u: norm + nonnegative norm-square, max weighted abs of
% Bernstein coefficients. State fixed, cap and all geometry planes fixed.
H=c.H;[r1,dth]=body_upper39(m.l,u(2:4),P,H);V1=0;
if c.dyn
 Td=c.kap*(m.z-m.e);nu=u(1);e1=m.e+H*Td+.5*H^2*nu;z1=e1+(Td+H*nu)/c.kap;
 eb=[m.e,m.e+.5*H*Td,e1];zb=[m.z,m.z+.5*H*(Td+nu/c.kap),z1];Vp=max(abs(eb)+2*abs(zb));V1=abs(e1)+2*abs(z1);in=1000-abs(nu);
else,Vp=abs(u(1)-c.T0);in=[u(1)-c.tl;c.th-u(1)];end
g=[c.R-r1;deg2rad(c.cap)-m.ang-dth-c.Cb*r1;sqrt(c.emax)-m.s-dth/sqrt(2)-H*c.f*Vp-c.Cb*r1/sqrt(2)-c.Ct*V1;c.Vmax-Vp;c.Vmax-V1;1-abs(u(2:4));in];ok=min(g)>=0;
end
function d=absdot52(x,xd)
if x==0,d=abs(xd);else,d=sign(x)*xd;end
end
function [ok,g]=ctgate52(m,c,P,u)
% Conservative upper Dini rates; not required to decrease inside core.
rr=norm(m.l);if rr==0,rd=norm(u(2:4));else,rd=m.l'*u(2:4)/rr;end
bd=norm(cross(m.l./P.J(:),[0;0;1]));Vd=0;V=m.V;
if c.dyn,T=c.T0+m.e;Td=c.kap*(m.z-m.e);Vd=absdot52(m.e,Td)+2*absdot52(m.z,Td+u(1)/c.kap);in=1000-abs(u(1));else,T=u(1);in=[T-c.tl;c.th-T];end
B=[c.R-rr;deg2rad(c.cap)-m.ang-c.Cb*rr;sqrt(c.emax)-m.s-c.Cb*rr/sqrt(2)-c.Ct*V;c.Vmax-V];
upper=[rd;bd+c.Cb*rd;bd/sqrt(2)+c.f*abs(T-c.T0)+c.Cb*rd/sqrt(2)+c.Ct*Vd;Vd];g=[4*B-upper;1-abs(u(2:4));in];ok=min(g)>=0;
end
function [x,c,env]=scene52(P,H,dyn,dt,az,beta,sp,gap,rate,sw)
% Independent initial states. Fixed obstacle for gap, not placed from margin.
ez=[0;0;1];d=[cosd(az);sind(az);0];ey=cross(ez,d);b=sind(beta)*d+cosd(beta)*ez;T0=12.5;cap=5;rel=25;c=design52(P,H,dyn,dt,b,T0,cap,rel);x=hover(P);x(1:4)=[cosd(beta/2);sind(beta/2)*ey];x(5:7)=rate*ey;q=-cosd(sw)*b+sind(sw)*(cosd(beta)*d-sind(beta)*ez);x(14:16)=q;x(17:19)=.08*ey;x(8:10)=[0;0;4];x(11:13)=[sp;0;0];if dyn,x=[x;T0;0];end
G=CBF_COMMON_GEOMETRY(P);env=struct('G',G,'spheres',[obs([gap;0;4],.35),obs([gap;0;5.8],.35)]);
end
function r=tilted_energy_domain52(P,H)
rows=cell(0,15);bad=false;cnt=0;
for dyn=[false true],for dt=[false true],for az=[45 -45 90 -90 135 -135],for gap=[1.5 2.5 4],for sp=[.5 1.5],for rate=[0 .25]
 [x,c,env]=scene52(P,H,dyn,dt,az,20,sp,gap,rate,8);tm=tic;[c,ok]=choose52(x,c,P,env);[m,g,yes]=member52(x,c,P);yes=yes&&ok;ms=1000*toc(tm);minph=NaN;minb=NaN;maxTilt=NaN;minFwd=NaN;steps=0;
 if yes
  cnt=cnt+1;minph=inf;minb=inf;maxTilt=0;minFwd=inf;for k=1:12
   u=witness52(m,c);if dt,[gate,~]=gate52(m,c,P,u);fun=@(t,y)actual43(t,y,u,P,dyn);else,[gate,~]=ctgate52(m,c,P,u);fun=@(t,y)actual43(t,y,witness52(state52(y,c,P),c),P,dyn);end
   bad=bad||~gate;[~,Y]=ode45(fun,linspace(0,H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
   for j=1:size(Y,1),z=Y(j,:)';Tv=u(1);if dyn,Tv=z(20);end;uu=u;if ~dt,uu=witness52(state52(z,c,P),c);end;minph=min(minph,phys48(z,zeros(6,1),[Tv Tv],uu(2:4),zeros(3,1),P,env,zeros(3,1),0));maxTilt=max(maxTilt,acosd(max(-1,min(1,rot44z52(z)))));minFwd=min(minFwd,z(11));end
   x=Y(end,:)';[m,g]=member52(x,c,P);minb=min(minb,min(g));bad=bad||min(g)<-1e-8||minph<-1e-8;steps=k;
  end
 end
 rows(end+1,:)={dyn,dt,az,gap,sp,rate,yes,min(g),minph,minb,maxTilt,minFwd,steps,ms,c.beta}; %#ok<AGROW>
end,end,end,end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Fixed reference tilt cap and relative square-root energy with angular momentum and thrust reserves. Fixed planes per obstacle chosen jointly via SAME accelerating witness; no fixed trajectory. CT and native DT, full torque. Infinite-time geometry requires positive lower acceleration in each plane; may accelerate indefinitely, no speed ceiling in research model. Independent initial states, not maximal viability.','cases',cell2table(rows,'VariableNames',{'D2T','DT','Azimuth','Gap','Speed','InitialRate','Member','LastMargin','SamplePhysical','MinEndpointMargin','MaxTilt','MinForwardSample','Cycles','SetupMs','ReferenceTilt'}));
end
function a=rot44z52(x)
R=rot44(x(1:4));a=R(3,3);
end
function [u,frac,nv,pass,ms]=select52(m,c,P,nom)
% Finite convex hull of certified inputs, then convex-combination QP.
% Always keep the proven witness. Nominal exact gate first.
tm=tic;w=witness52(m,c);
[good,~]=gate52(m,c,P,w);assert(good,'CBF52:Witness','Witness gate failed');[pass,~]=gate52(m,c,P,nom);if pass,u=nom;frac=1;nv=1;ms=1000*toc(tm);return;end
W=diag([1;10;10;10]);if c.dyn,W(1,1)=.01;end
V=w;dirs=[nom-w,diag([c.Vmax;.5;.5;.5]),-diag([c.Vmax;.5;.5;.5])];if c.dyn,dirs(1,2)=300;dirs(1,6)=-300;end
for k=1:size(dirs,2)
 lo=0;hi=1;for j=1:20,a=(lo+hi)/2;if gate52(m,c,P,w+a*dirs(:,k)),lo=a;else,hi=a;end,end;V(:,end+1)=w+.999*lo*dirs(:,k); %#ok<AGROW>
end
nv=size(V,2);u=V(:,2);cost=norm(W*(u-nom));for k=1:nv,if norm(W*(V(:,k)-nom))<cost,u=V(:,k);cost=norm(W*(u-nom));end,end
% qp objective ||W(V lambda-nom)||^2, lambda simplex. Validate numerically.
try,Q=W*V;[a,~,flag]=quadprog(2*(Q'*Q)+1e-12*eye(nv),-2*Q'*W*nom,[],[],ones(1,nv),1,zeros(nv,1),ones(nv,1),[],optimoptions('quadprog','Display','off'));if flag>0&&all(a>=-1e-10),a=max(0,a);a=a/sum(a);v=V*a;if gate52(m,c,P,v)&&norm(W*(v-nom))<=cost,u=v;end,end;catch,end
if ~gate52(m,c,P,u),u=w;end;frac=1-norm(W*(u-nom))/max(norm(W*(w-nom)),eps);ms=1000*toc(tm);
end
function r=joint_action_polytope52(P,H)
rows=cell(0,11);bad=false;cnt=0;
for dyn=[false true],for dt=[false true],for az=[90 -90],for rate=[0 .25]
 [x,c,env]=scene52(P,H,dyn,dt,az,20,1,4,rate,8);[c,ok]=choose52(x,c,P,env);[m,~,yes]=member52(x,c,P);if ~ok||~yes,continue;end
 w=witness52(m,c);for j=1:20,nom=w+[.4*sin(j);.3*cos(j);.25*sin(2*j);.2*cos(3*j)];if dyn,nom(1)=w(1)+200*sin(j);end
  if dt,[u,fr,nv,pass,ms]=select52(m,c,P,nom);[gg,g]=gate52(m,c,P,u);else,tm=tic;pass=ctgate52(m,c,P,nom);lo=0;hi=1;for z=1:22,a=(lo+hi)/2;if ctgate52(m,c,P,w+a*(nom-w)),lo=a;else,hi=a;end,end;u=w+.999*lo*(nom-w);if pass,u=nom;lo=1;end;fr=lo;nv=2;[gg,g]=ctgate52(m,c,P,u);ms=1000*toc(tm);end
  cnt=cnt+1;bad=bad||~gg;rows(end+1,:)={dyn,dt,az,rate,j,pass,fr,nv,min(g),norm(u-nom),ms}; %#ok<AGROW>
 end
end,end,end,end
r=struct('passed',~bad&&cnt>0,'scope','CT upper Dini CBF gate with line projection; DT convex hull of finite certified vertices, simplex QP and recheck. Not complete safe input set or full-domain optimum. Nominal is synthetic, not HLC.','cases',cell2table(rows,'VariableNames',{'D2T','DT','Azimuth','Rate','Trial','NominalSafe','CorrectionImprovement','Vertices','GateMargin','Correction','SelectMs'}));
end
function r=active_nominal_filter52(P,H)
rows=cell(0,13);bad=false;cnt=0;
for dyn=[false true],for az=[90 -90],for gap=[2.5 4]
 [x,c,env]=scene52(P,H,dyn,true,az,20,1,gap,0,8);[c,ok]=choose52(x,c,P,env);[m,~,yes]=member52(x,c,P);if ~ok||~yes,continue;end;cnt=cnt+1;
 for k=1:ceil(2/H)
  % Alternating deliberately strong commands, including unsafe commands.
  nom=[c.T0+.7*sin(.3*k);.45*sin(.23*k);.4*cos(.17*k);.2*sin(.37*k)];if dyn,nom(1)=350*sin(.3*k);end
  [u,fr,nv,pass,ms]=select52(m,c,P,nom);[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));ph=inf;fw=inf;
  for j=1:size(Y,1),z=Y(j,:)';T=u(1);if dyn,T=z(20);end;ph=min(ph,phys48(z,zeros(6,1),[T T],u(2:4),zeros(3,1),P,env,zeros(3,1),0));fw=min(fw,z(11));end
  x=Y(end,:)';[m,g]=member52(x,c,P);bad=bad||min(g)<-1e-8||ph<-1e-8;rows(end+1,:)={dyn,az,gap,k,pass,fr,nv,min(g),ph,fw,x(8),x(9),ms}; %#ok<AGROW>
  if min(g)<0,bad=true;break;end
 end
end,end,end
r=struct('passed',~bad&&cnt>0&&any(~cell2mat(rows(:,5))),'scope','Every held cycle synthetic active nominal, convex certified action selection, fixed cap/planes; physical ODE audit. 2s only, not necessarily obstacle passage/rejoin. No HLC, no WCET.','cases',cell2table(rows,'VariableNames',{'D2T','Azimuth','Gap','Cycle','NominalPassed','Improvement','Vertices','EndMargin','SamplePhysical','ForwardSample','LoadX','LoadY','SelectMs'}));
end
function r=yaw_fixed_audit52(P,H)
% Principal-axis y rotation with zero yaw and roll is an exact invariant
% subset. Do not silently set yaw torque of general 3D witness to zero.
rows=cell(0,9);bad=false;cnt=0;
for dyn=[false true],for rate=[0 .25 .5],for beta=[15 25]
 [x,c,env]=scene52(P,H,dyn,true,0,beta,1,4,rate,8);env.spheres=obs([-3;0;4],.35);[c,ok]=choose52(x,c,P,env);[m,~,yes]=member52(x,c,P);if ~ok||~yes,continue;end;cnt=cnt+1;
 for k=1:8
  w=witness52(m,c);nom=w+[.3;0;.3*sin(k);0];if dyn,nom(1)=200*sin(k);end
  % Restrict input to y torque; line search only, preserve invariant slice.
  lo=0;hi=1;for j=1:22,a=(lo+hi)/2;if gate52(m,c,P,w+a*(nom-w)),lo=a;else,hi=a;end,end;u=w+.999*lo*(nom-w);
  [~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),[0 H],x,odeset('RelTol',1e-11,'AbsTol',1e-13));x=Y(end,:)';[m,g]=member52(x,c,P);err=max(abs(x([2 4 5 7])));bad=bad||err>1e-9||min(g)<-1e-8||u(4)~=0;rows(end+1,:)={dyn,rate,beta,k,lo,u(4),err,min(g),true}; %#ok<AGROW>
 end
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact principal-axis y rotation with tau_x=tau_z=0, diagonal inertia. Zero yaw special case, NOT arbitrary externally prescribed production yaw torque. General full-torque guarantee must not be reused with yaw removed.','cases',cell2table(rows,'VariableNames',{'D2T','Rate','Tilt','Cycle','Fraction','YawTorque','SliceError','Margin','RestrictedSlice'}));
end

function r=planar_side_pass52(P,H)
% Exact forward-transverse symmetry for the tilted side/upward maneuver.
% This is not a trajectory reference or a prescribed terminal position.
rows=cell(0,21);bad=false;cnt=0;
for dyn=[false true],for sg=[-1 1],for gap=[2.5 4]
 az=sg*90;[x,c,env]=scene52(P,H,dyn,true,az,20,1,gap,0,8);
 % Make the invariant plane exact, not merely cos(pi/2) small.
 x([3 4 6 7 14 18 19])=0;x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));R=rot44(x(1:4));c=design52(P,H,dyn,true,R(:,3),12.5,5,25);[c,ok]=choose52(x,c,P,env);[m,~,yes]=member52(x,c,P);if ~ok||~yes,rows(end+1,:)={dyn,sg,gap,false,0,0,0,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN};continue;end
 cnt=cnt+1;minph=inf;minb=inf;minfw=inf;err=0;np=0;nc=0;ms=0;steps=0;maxSpeed=0;maxZ=-inf;parts=inf(3,1);maxQ=0;
 for k=1:ceil((gap+1.5)/H)
  tm=tic;w=witness52(m,c);nom=w+[.5*sin(k*.3);.3*sin(k*.17);0;0];if dyn,nom(1)=200*sin(k*.3);end
  pass=gate52(m,c,P,nom);if pass,u=nom;np=np+1;else,lo=0;hi=1;for j=1:22,a=(lo+hi)/2;if gate52(m,c,P,w+a*(nom-w)),lo=a;else,hi=a;end,end;u=w+.999*lo*(nom-w);nc=nc+1;end
  ms=max(ms,1000*toc(tm));bad=bad||~gate52(m,c,P,u);[~,Y]=ode45(@(t,y)actual43(t,y,u,P,dyn),linspace(0,H,5),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
  for j=1:size(Y,1),z=Y(j,:)';T=u(1);if dyn,T=z(20);end;minph=min(minph,phys48(z,zeros(6,1),[T T],u(2:4),zeros(3,1),P,env,zeros(3,1),0));minfw=min(minfw,z(11));maxSpeed=max(maxSpeed,norm(z(11:13)));maxZ=max(maxZ,z(10));parts=min(parts,partclear52(z,P,env));maxQ=max(maxQ,acosd(max(-1,min(1,-z(16)))));err=max(err,max(abs([z(3:4);z(6:7);z(14);z(18:19);z(11)-1])));end
  x=Y(end,:)';[m,g]=member52(x,c,P);minb=min(minb,min(g));steps=k;if min(g)<0,bad=true;break;end
 end
 passed=x(8)>=gap+1.5-1e-8;bad=bad||~passed||minph<-1e-8||err>1e-8;rows(end+1,:)={dyn,sg,gap,passed,steps,np,nc,minph,minb,minfw,err,x(8),x(9),x(10),ms,maxSpeed,maxZ,parts(1),parts(2),parts(3),maxQ}; %#ok<AGROW>
end,end,end
r=struct('passed',~bad&&cnt>0,'scope','Exact y-z plane of body thrust and cable, x velocity conserved, zero y/z torques. True side/upward passage with varying held thrust and x torque, no position tracking. Core permits indefinite acceleration, no flight envelope/speed ceiling or original route rejoin. No general prescribed yaw guarantee.','cases',cell2table(rows,'VariableNames',{'D2T','Side','Gap','Passed','Cycles','NominalPassed','Corrected','SamplePhysical','MinMember','ForwardLowerExact','SliceError','EndX','EndY','EndZ','MaxSelectMs','MaxLoadSpeed','MaxLoadZ','SampleLoadClearance','SampleDroneClearance','SampleCableClearance','MaxCableDeg'}));
end

function g=partclear52(x,P,env)
p=x(8:10);pq=p-P.cableL*x(14:16);G=env.G;r=[G.loadSafetyRadius;G.droneSafetyRadius;G.cableSafetyRadius];g=[p(3);pq(3);min(p(3),pq(3))]-r;
for j=1:numel(env.spheres),o=env.spheres(j);z=o.center;g=min(g,[norm(z-p);norm(z-pq);segdist47(z,p,pq)]-o.params.radius-r);end
end
