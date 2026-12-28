"""Generate isolated instrumentation from the frozen FA71 and repository sources."""
from pathlib import Path
import os
D=Path(os.environ.get('FA72_DIR','/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228')).resolve();E=D.parent/'FA71_20261228';R=Path.home()/'flyagle/eskf_localizer'
D.mkdir(parents=True,exist_ok=True)
for name in ['sim_closed','fault','l44','l7']:
 for suffix in ('.in','.yaml'):
  dest=D/(name+suffix)
  if not dest.exists():dest.symlink_to(E/(name+suffix))
p= D/'trace.hpp';s=(E/'trace.hpp').read_text().replace('#include <Eigen/Core>','#include <Eigen/Core>\n#include <atomic>');s=s.replace('inline thread_local uint64_t event_id=0, transaction_id=0;','inline std::atomic<uint64_t> last_commit_id{0};\ninline thread_local uint64_t event_id=0, transaction_id=0;');p.write_text(s)
s=(E/'delayed_replay.cpp').read_text().replace('      fa71::event_id=fa71::transaction_id=0;','      if(fa71::committed) fa71::last_commit_id.store(fa71::transaction_id);\n      fa71::event_id=fa71::transaction_id=0;');(D/'replay_publish.cpp').write_text(s)
s='#include "trace.hpp"\n'+(R/'src/ros/eskf_node.cpp').read_text();needle='        output_->publishEstimate(slot, historical ? held : snapshot.held);';assert s.count(needle)==1
s=s.replace(needle,'''        if (fa71::enabled(slot.x.stamp_ns)) {
          Eigen::MatrixXd x(4,3); x.row(0)=slot.x.p.transpose(); x.row(1)=slot.x.v.transpose();
          x.row(2)=slot.x.bg.transpose(); x.row(3)=slot.x.ba.transpose();
          fa71::transaction_id=fa71::last_commit_id.load(); fa71::event_stamp=slot.x.stamp_ns;
          fa71::record(slot.x.stamp_ns,"PUBLISH_RAW",{{"x",x},{"R",slot.x.R},{"P",slot.P}});
          fa71::transaction_id=0;fa71::event_stamp=0;
        }
'''+needle);(D/'node_publish.cpp').write_text(s)
