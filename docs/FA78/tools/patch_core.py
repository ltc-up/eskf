from pathlib import Path
src=Path.home()/'flyagle/eskf_localizer/src/estimation/delayed_replay.cpp'
s=src.read_text()
old='  const bool repeated_view = rear_model_ == RearModel::DirectionalContact &&'
new='''  const bool common_map = o.source == "LIDAR" && o.R.rows() == 6 &&
      e.robust_mode == SensorEvent::RobustMode::None && e.robust_bound_diagonal.size()==3;
  Eigen::MatrixXd common_projection;
  const bool repeated_view = !common_map && rear_model_ == RearModel::DirectionalContact &&'''
assert old in s;s=s.replace(old,new)
old='  const Estimate update_before = s.estimate;'
new='''  if (common_map) {
    const auto &prm=e.robust_bound_diagonal; // diagnostic [scale,f,yaw]; no ABI change
    const double scale=prm[0], f=prm[1], heading=prm[2];
    if (!(std::isfinite(scale)&&scale>=1&&std::isfinite(f)&&f>=-1&&f<=1&&std::isfinite(heading))) {
      reason="FA78_POLICY_INVALID";return true;
    }
    // Preserve native full pose physical/NIS gate, then modify the effective
    // measurement dimension/covariance. The probe is never committed.
    Estimate probe=s.estimate;
    const auto full_result=josephUpdate(probe,o);
    if (!full_result.accepted) {
      if(update)*update=full_result;
      reason=o.source+":"+full_result.reason;return true;
    }
    const Eigen::Vector2d u(std::cos(heading),std::sin(heading)), n(-u.y(),u.x());
    raw_nis=full_result.nis;
    if(f==0.) {
      common_projection=Eigen::MatrixXd::Zero(5,6);
      common_projection.block<1,2>(0,0)=u.transpose();
      common_projection.block<4,4>(1,2)=Eigen::Matrix4d::Identity();
      o.residual=(common_projection*o.residual).eval();
      o.H=(common_projection*o.H).eval();
      o.R=(common_projection*o.R*common_projection.transpose()).eval();
      o.nis_limit=0.;
    } else {
      const double mult=f<0?scale:1./f;
      Eigen::MatrixXd T=Eigen::MatrixXd::Identity(6,6);
      T.topLeftCorner<2,2>()+=(std::sqrt(mult)-1.)*n*n.transpose();
      o.R=(T*o.R*T.transpose()).eval();
      o.nis_limit=0.;
    }
  }
  const Estimate update_before = s.estimate;'''
assert s.count(old)==1;s=s.replace(old,new)
s=s.replace('r.observation_dimension = lidar_reduced_pose ? lidar_projection.rows() : 6;', 'r.observation_dimension = o.H.rows();')
s=s.replace('r.reliable_projection = Eigen::Matrix<double, 6, 6>::Identity();','r.reliable_projection = common_projection.rows()>0 ? common_projection : Eigen::MatrixXd::Identity(6,6);')
s=s.replace('r.raw_nis = ndt_scale ? raw_nis : r.nis;', 'r.raw_nis = (ndt_scale || common_map) ? raw_nis : r.nis;')
Path('delayed_replay_fa78.cpp').write_text(s)
