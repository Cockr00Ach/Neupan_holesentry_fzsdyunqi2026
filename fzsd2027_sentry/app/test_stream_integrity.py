"""Compiled driver/native guards against the exact field discontinuity class."""
from pathlib import Path
import subprocess
import json
import numpy as np
ROOT=Path(__file__).resolve().parents[1]


def test_driver_never_wraps_cross_gap_frame_and_native_latches(tmp_path):
    driver=ROOT/'src/hardware/livox_ros_driver2/src/comm/frame_time_guard.h'
    native=ROOT/'src/hardware/point_lio/include/input_time_guard.hpp'
    source=tmp_path/'guard.cpp';exe=tmp_path/'guard'
    source.write_text('#include <vector>\n#include <cassert>\n#include "'+str(driver)+'"\n#include "'+str(native)+'"\n'+r'''
struct Point { std::uint64_t offset_time; };
int main(){
  const std::uint64_t base=1796763710490372200ULL;
  std::vector<Point> normal{{base+20000000},{base},{base+10000000}};
  assert(livox_ros::valid_frame_times(normal,base,250000000));
  std::vector<Point> crossed{{base},{base+5677682176ULL}};
  assert(!livox_ros::valid_frame_times(crossed,base,250000000));
  assert(!livox_ros::valid_frame_times(crossed,base,10000000000ULL));
  assert(livox_ros::discontinuous_packet(base+5677682176ULL,base));
  assert(!livox_ros::discontinuous_packet(base+1000000,base));
  InputTimeGuard guard;
  assert(guard.observe(1,1796763710.4886246,.25));
  assert(!guard.observe(1,1796763716.1687288,.25));
  assert(guard.fault=="imu_source_gap");
  assert(!guard.observe(0,1796763716.18,.25));
  InputTimeGuard malformed;malformed.invalid_scan();
  assert(!malformed.observe(1,1.,.25));
}
''')
    subprocess.run(['g++','-std=c++17',str(source),'-o',str(exe)],check=True,capture_output=True)
    subprocess.run([str(exe)],check=True)


def test_imported_records_show_input_gap_before_native_blowup():
    for path in (ROOT/'verification/2026-12-09/localization_drift').glob('robot_*.json'):
        data=json.loads(path.read_text());imu=data['rows']['/sensors/mid360/livox/imu']
        k=int(np.argmax(np.diff([r['s'] for r in imu])));last,resume=imu[k:k+2]
        assert 5.6<resume['s']-last['s']<5.8
        native=data['rows']['/sensors/mid360/aft_mapped_to_init']
        first=next(r for r in native if r['t']>=resume['t'] and np.linalg.norm(r['v'])>5.)
        assert 0<=first['t']-resume['t']<.02
