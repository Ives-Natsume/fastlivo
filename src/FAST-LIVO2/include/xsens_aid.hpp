#pragma once
#include "common_lib.h"
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <Eigen/Cholesky>
#include <deque>
#include <cmath>
#include <stdexcept>

// Single-threaded LIVMapper::run / spinOnce. Input already time corrected.
class XsensAid {
  using Vec = Eigen::Vector3d;
  using Mat = Eigen::Matrix3d;
  using Quat = Eigen::Quaterniond;
  using Msg = sensor_msgs::Imu;
  std::deque<Msg::ConstPtr> buf;
  bool att=false, zv=false, aligned=false, anchored=false, active=false;
  double window=.5, gyro=.015, acc=.15, noise=.05, dwell=.8, vs=.02;
  double rate=10, roll=1, pitch=1, yaw=5, radius=.015, ref=0;
  double previous=-1, since=-1, lastAtt=-1e12;
  Vec anchor=Vec::Zero();
  Mat align=Mat::Identity();
  static constexpr double rad(){return 0.017453292519943295;}
  static double stamp(const Msg::ConstPtr &m){return m->header.stamp.toSec();}
  static bool rotation(const Msg &m,Quat &q){
    auto &o=m.orientation;
    q=Quat(o.w,o.x,o.y,o.z);
    if(m.orientation_covariance[0]<0 || !(std::abs(q.norm()-1)<.02)) return false;
    q.normalize();
    return true;
  }
  // Local right perturbations: [dtheta, dp, exposure, dv, bg, ba, dg].
  static bool correct(StatesGroup &s,int col,const Vec &r,const Mat &R){
    using Dyn=Eigen::MatrixXd;
    Dyn P=.5*(s.cov+s.cov.transpose());
    Mat S=P.block<3,3>(col,col)+R;
    if(!S.allFinite() || !r.allFinite()) return false;
    Eigen::LLT<Mat> llt(S);
    if(llt.info()!=Eigen::Success || r.dot(llt.solve(r))>16.27) return false;
    Dyn K=llt.solve(P.middleRows(col,3)).transpose();
    Eigen::Matrix<double,DIM_STATE,1> dx=K*r;
    if(!dx.allFinite() || dx.head<3>().norm()>3*rad() || dx.segment<3>(3).norm()>.1) return false;
    Dyn A=Dyn::Identity(DIM_STATE,DIM_STATE);
    A.middleCols(col,3)-=K;
    Dyn post=A*P*A.transpose()+K*R*K.transpose();
    Mat skew;
    skew<<0,-dx[2],dx[1],dx[2],0,-dx[0],-dx[1],dx[0],0;
    Dyn G=Dyn::Identity(DIM_STATE,DIM_STATE);
    G.topLeftCorner<3,3>()-=.5*skew;
    Dyn out=G*post*G.transpose();
    if(!out.allFinite() || out.diagonal().minCoeff() < -1e-10) return false;
    s+=dx;
    s.cov=.5*(out+out.transpose());
    return true;
  }
public:
  void configure(ros::NodeHandle &nh,const std::string &topic){
    ros::NodeHandle a(nh,"xsens_attitude"), z(nh,"zupt");
    a.param("enable",att,false); z.param("enable",zv,false);
    if(!att && !zv) return;
    if(nh.resolveName(topic)!="/imu/data") throw std::runtime_error("Xsens aid expects /imu/data");
    a.param("roll_std_deg",roll,1.); a.param("pitch_std_deg",pitch,1.);
    a.param("yaw_std_deg",yaw,5.); a.param("update_rate",rate,10.);
    z.param("window_duration",window,.5); z.param("gyro_threshold",gyro,.015);
    z.param("acc_threshold",acc,.15); z.param("acc_std_threshold",noise,.05);
    z.param("stationary_duration",dwell,.8); z.param("velocity_std",vs,.02);
    z.param("max_displacement",radius,.015);
    for(double v:{roll,pitch,yaw,rate,window,gyro,acc,noise,dwell,vs,radius})
      if(!(v>0 && std::isfinite(v))) throw std::runtime_error("Invalid Xsens aid parameter");
    ROS_INFO("[XS] attitude=%d zupt=%d",int(att),int(zv));
  }
  void push(const Msg::ConstPtr &m){
    if(!att && !zv) return;
    if(!buf.empty() && stamp(m)<=stamp(buf.back())) return;
    buf.push_back(m);
    while(buf.size()>20000 || stamp(m)-stamp(buf.front())>window+4.) buf.pop_front();
  }
  void update(StatesGroup &s,double t,int features){
    if(!att && !zv) return;
    if(t<=previous) return;
    if(previous<0 || t-previous>.25) anchored=false;
    previous=t;
    while(buf.size()>1 && stamp(buf[1])<=t-window) buf.pop_front();
    Msg::ConstPtr lo,hi;
    Vec sum=Vec::Zero(),sq=Vec::Zero();
    int n=0;
    bool quiet=features>=30;
    double last=-1, peak=0;
    for(const auto &m:buf){
      double u=stamp(m);
      if(u>t){hi=m;break;}
      lo=m;
      if(last>=0 && u-last>.04) quiet=false;
      last=u;
      auto &a=m->linear_acceleration; auto &w=m->angular_velocity;
      Vec v(a.x,a.y,a.z);
      if(!v.allFinite() || !(Vec(w.x,w.y,w.z).norm()<gyro)) quiet=false;
      peak=std::max(peak,std::abs(v.norm()-(ref>0?ref:9.81)));
      sum+=v; sq+=v.cwiseProduct(v); ++n;
    }
    if(!lo || t-last>.02){anchored=false;active=false;ROS_WARN_THROTTLE(2,"[XS] stale IMU");return;}
    Vec mean=sum/double(n);
    quiet=quiet && n>=10 && stamp(buf.front())<=t-window && peak<acc &&
      (sq/double(n)-mean.cwiseProduct(mean)).maxCoeff()<noise*noise;
    if(!quiet) anchored=false;
    else if(!anchored || (s.pos_end-anchor).norm()>radius){
      anchor=s.pos_end; since=t; anchored=true;
    }
    bool still=anchored && t-since>=dwell;
    if(still && ref==0) ref=mean.norm();
    bool used=false,zero=false;
    double angle=-1;
    if(att && t-lastAtt>=1./rate-1e-6){
      Quat q,q2;
      bool valid=rotation(*lo,q);
      if(valid && t-last>1e-6){
        if(hi && stamp(hi)-last<=.04 && rotation(*hi,q2))
          q=q.slerp((t-last)/(stamp(hi)-last),q2);
        else valid=t-last<=.005;
      }
      if(valid){
        Mat body=q.toRotationMatrix();
        if(!aligned && still){
          align=s.rot_end*body.transpose(); aligned=true;
          ROS_INFO("[XS] aligned at %.6f",t);
        }
        if(aligned){
          lastAtt=t;
          Eigen::AngleAxisd aa(s.rot_end.transpose()*align*body);
          angle=aa.angle()/rad();
          Vec sigma(roll*rad(),pitch*rad(),yaw*rad());
          Mat B=s.rot_end.transpose()*align;
          Mat R=B*sigma.cwiseProduct(sigma).asDiagonal()*B.transpose();
          if(angle<15) used=correct(s,0,aa.axis()*aa.angle(),R);
        }
      } else ROS_WARN_THROTTLE(2,"[XS] invalid or unsynchronized quaternion");
    }
    if(zv && still && s.vel_end.norm()<.20)
      zero=correct(s,7,-s.vel_end,Mat::Identity()*(vs*vs));
    if(active!=still) ROS_INFO("[XS] t=%.6f still=%d",t,int(still));
    active=still;
    ROS_INFO_THROTTLE(.5,"[XS] t=%.4f matches=%d still=%d aligned=%d angle_deg=%.3f att_used=%d zupt_used=%d speed=%.4f",
      t,features,int(still),int(aligned),angle,int(used),int(zero),s.vel_end.norm());
  }
};
