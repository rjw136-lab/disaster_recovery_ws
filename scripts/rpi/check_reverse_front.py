"""Offline executable tests of the actual driver expression blocks. No ROS graph or motor access."""
from pathlib import Path
import re
import subprocess
import tempfile
root = Path('src/turtlebot3_node')
cmd = (root / 'src/turtlebot3.cpp').read_text()
joint = (root / 'src/sensors/joint_state.cpp').read_text()
sensor = (root / 'src/sensors/sensor_state.cpp').read_text()
ticks=sensor[sensor.index('extern_control_table.present_position_right.length);')+len('extern_control_table.present_position_right.length);'):sensor.index('  msg->battery =')]
blocks = re.findall(r'(?:const double linear_x = [^;]+;\s*)?data\.dword\[0\] = .*?data\.dword\[5\] = [^;]+;',cmd[cmd.index('void TurtleBot3::cmd_vel_callback()'):],re.S)
assert len(blocks) == 2
start = joint.index('msg->name.push_back(wheel_right_joint_);')+len('msg->name.push_back(wheel_right_joint_);')
joints = joint[start:joint.index('// msg->effort',start)]
source = r'''
#include <vector>
#include <array>
#include <limits>
#include <iostream>
#include <cmath>
#include <cstdint>
struct Vector { double x{}, y{}, z{}; };
struct Twist { Vector linear, angular; };
struct Stamped { Twist twist; };
struct Packet { int32_t dword[6]; };
struct JointState { std::vector<double> position, velocity; };
Packet plain(Twist* msg, bool reverse_front_) {
  Packet data{};
  @CMD@
  return data;
}
Packet stamped(Stamped* msg, bool reverse_front_) {
  Packet data{};
  @STAMPED@
  return data;
}
JointState feedback(std::array<int32_t,2> last_diff_position, std::array<int32_t,2> velocity, bool reverse_front_) {
  JointState out; auto *msg=&out;
  constexpr double TICK_TO_RAD=0.001533981, RPM_TO_MS=0.229*0.0034557519189487725;
  @JOINTS@
  return out;
}
struct Sensors {int32_t left_encoder,right_encoder;};
Sensors read_ticks(int32_t a,int32_t b,bool reverse_front_){
 Sensors s{a,b};auto* msg=&s;
 @TICKS@
 return s;
}
int count=0;
void require(bool ok, const char *what) {
  ++count;
  if (!ok) { std::cerr<<"failed check "<<count<<": "<<what<<"\n"; std::exit(1); }
}
int main(){
 for(bool on : {false,true}){
  for(double v : {-0.22,-0.055,-0.04,0.,0.04,0.055,0.22}){
   for(double w : {-2.84,-0.6,0.,0.6,2.84}){
    Twist t{}; t.linear.x=v; t.angular.z=w; Stamped s{t};
    for(auto packet: {plain(&t,on),stamped(&s,on)}) {
     require(packet.dword[0]==(on?-1:1)*int(v*100),"OpenCR linear command");
     require(packet.dword[5]==int(w*100),"OpenCR yaw command");
     for(int i=1;i<5;i++) require(packet.dword[i]==0,"unused axes");
     const int vel=packet.dword[0]*100;
     const int yaw=packet.dword[5]*8;
     std::array<int32_t,2> raw={vel-yaw,vel+yaw};
     auto echo=feedback(raw,raw,on);
     require(std::abs((echo.position[0]+echo.position[1])/0.001533981-2*int(v*100)*100)<1e-8,"translation roundtrip");
     require(std::abs((echo.position[1]-echo.position[0])/0.001533981-2*yaw)<1e-8,"yaw roundtrip");
    }
   }
  }
  for(int a : {0,1,-1,105,-920,std::numeric_limits<int32_t>::min(),std::numeric_limits<int32_t>::max()}){
    for(int b : {0,1,-1,210,-770,std::numeric_limits<int32_t>::min(),std::numeric_limits<int32_t>::max()}){
      auto y=feedback({a,b},{b,a},on);
      auto e=read_ticks(a,b,on);
      require(uint32_t(e.left_encoder)==(on?0u-uint32_t(b):uint32_t(a)),"left encoder");
      require(uint32_t(e.right_encoder)==(on?0u-uint32_t(a):uint32_t(b)),"right encoder");
      require(y.position.size()==2 && y.velocity.size()==2,"size");
      require(y.position[0]==0.001533981*(on?-double(b):double(a)),"left position");
      require(y.position[1]==0.001533981*(on?-double(a):double(b)),"right position");
      require(y.velocity[0]==(0.229*0.0034557519189487725)*(on?-double(a):double(b)),"left velocity");
      require(y.velocity[1]==(0.229*0.0034557519189487725)*(on?-double(b):double(a)),"right velocity");
    }
  }
 }
 std::cout<<count<<" C++ checks passed\n";
}
'''.replace('@CMD@',blocks[0]).replace('@STAMPED@',blocks[1]).replace('@JOINTS@',joints).replace('@TICKS@',ticks)
with tempfile.TemporaryDirectory() as work:
    (Path(work) / 'extracted.cpp').write_text(source)
    subprocess.run(['g++', '-std=c++17', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    'extracted.cpp', '-o', 'offline'], cwd=work, check=True)
    subprocess.run(['./offline'], cwd=work, check=True)
assert 'declare_parameter<bool>("wheels.reverse_front", false, descriptor)' in cmd
assert 'descriptor.read_only = true;' in cmd
assert '"base_link",\n      reverse_front_' in cmd
assert 'reverse_front_(reverse_front)' in joint and 'reverse_front_(reverse_front)' in sensor
assert 'is_connected_sonar,\n      reverse_front_' in cmd
print('default off, immutable startup parameter wired to joint publisher')
