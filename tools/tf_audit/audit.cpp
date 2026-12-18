#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <set>
#include <map>
#include <iomanip>
using namespace std::chrono_literals;
int main(int argc,char**argv){
 rclcpp::init(argc,argv);
 auto n=std::make_shared<rclcpp::Node>("edges_tf_audit");
 std::map<std::string,std::set<std::string>> edges;
 auto cb=[&](tf2_msgs::msg::TFMessage::ConstSharedPtr m,const rclcpp::MessageInfo &info){
  std::ostringstream id;
  for(auto byte:info.get_rmw_message_info().publisher_gid.data)
   id<<std::hex<<std::setfill('0')<<std::setw(2)<<int(byte);
  for(auto &t:m->transforms)edges[t.child_frame_id].insert(t.header.frame_id+" "+id.str());
 };
 auto a=n->create_subscription<tf2_msgs::msg::TFMessage>("/tf",100,cb);
 auto b=n->create_subscription<tf2_msgs::msg::TFMessage>("/tf_static",rclcpp::QoS(100).transient_local(),cb);
 auto end=std::chrono::steady_clock::now()+22s;
 while(std::chrono::steady_clock::now()<end){rclcpp::spin_some(n);std::this_thread::sleep_for(30ms);}
 bool ok=edges.size()==7;
 for(auto &[k,v]:edges){ok=ok && v.size()==1;for(auto &src:v)std::cout<<k<<" <- "<<src<<"\n";}
 rclcpp::shutdown();return ok?0:1;
}
