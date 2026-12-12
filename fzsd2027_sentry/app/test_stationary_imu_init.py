"""Exercise the native stationary calibration against motion, gaps and duplicate time."""
from pathlib import Path
import subprocess


def test_stationary_calibration_requires_continuous_quiet_unique_measurements(tmp_path):
    header=Path(__file__).resolve().parents[1]/'src/hardware/point_lio/include/stationary_imu_init.hpp'
    source=tmp_path/'stationary.cpp';exe=tmp_path/'stationary'
    source.write_text('#include <cassert>\n#include "'+str(header)+'"\n'+r'''
int main() {
  Eigen::Vector3d acc(0.,-.75,std::sqrt(1.-.75*.75)), bias(.002,-.003,.001);
  StationaryImuInit quiet;
  for(int i=0;i<399;++i) assert(!quiet.observe(1.+i*.005,acc,bias,2.));
  // Repeated source stamps cannot substitute for elapsed stationary time.
  for(int i=0;i<500;++i) assert(!quiet.observe(2.99,acc,bias,2.));
  bool ready=false;
  for(int i=399;i<420;++i) ready=quiet.observe(1.+i*.005,acc,bias,2.)||ready;
  assert(ready && (quiet.mean_acc-acc).norm()<1e-10 && (quiet.mean_gyro-bias).norm()<1e-10);
  StationaryImuInit moving;
  for(int i=0;i<700;++i) assert(!moving.observe(1.+i*.005,acc,Eigen::Vector3d(0,0,.15),2.));
  StationaryImuInit vibration;
  for(int i=0;i<700;++i) assert(!vibration.observe(1.+i*.005,acc+(i%2?1:-1)*Eigen::Vector3d(.1,0,0),bias,2.));
  StationaryImuInit gap;
  for(int i=0;i<350;++i) assert(!gap.observe(1.+i*.005,acc,bias,2.));
  assert(!gap.observe(4.,acc,bias,2.));
  for(int i=1;i<390;++i) assert(!gap.observe(4.+i*.005,acc,bias,2.));
}
''')
    subprocess.run(['g++','-std=c++17','-I/usr/include/eigen3',str(source),'-o',str(exe)],check=True,capture_output=True)
    subprocess.run([str(exe)],check=True,capture_output=True)
