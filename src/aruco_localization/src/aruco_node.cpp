// aruco_node: one node from the camera image to tag poses.
//
// Replaces the old chain (external detector -> aruco_manager/tag_manager_node
// -> aruco_localization/localization_node). It:
//   1. detects ArUco tags in the camera image (OpenCV aruco, solvePnP IPPE_SQUARE),
//   2. publishes the pose of the configured tags (published_tag_ids, e.g. the
//      box tags) in the robot frame on ~/tags (aruco_interfaces/DetectedTagArray),
//   3. serves ~/init_pose (aruco_interfaces/InitPose): when >= 2 different fixed
//      table tags (localization_tag_ids) are in the same recent frame, fits the
//      robot pose in the map frame from their known table positions, returns it
//      and (optionally) publishes it on /initialpose.
// It does not localize during the match: map -> odom comes from the Lighthouse
// localization (rp2040_bridge).

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <aruco_interfaces/msg/detected_tag_array.hpp>
#include <aruco_interfaces/srv/init_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

namespace
{
struct TablePose { double x, y; };
struct Seen2D { int id; double x, y; };  // tag centre in the robot frame (m)
}  // namespace

class ArucoNode : public rclcpp::Node
{
public:
  ArucoNode()
  : Node("aruco_node")
  {
    // ---- image and detection
    camera_topic_ = declare_parameter<std::string>("camera_topic", "/camera/image_raw");
    const int dict_id = declare_parameter<int>("aruco_dict", 0);  // 0 = DICT_4X4_50
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
    fisheye_ = declare_parameter<bool>("fisheye", false);
    auto K = declare_parameter<std::vector<double>>(
      "camera_matrix", {600.0, 0.0, 640.0, 0.0, 600.0, 360.0, 0.0, 0.0, 1.0});
    auto D = declare_parameter<std::vector<double>>("dist_coeffs", {0.0, 0.0, 0.0, 0.0, 0.0});
    // ---- camera extrinsics in robot_frame (camera_link axes: x forward, y left, z up)
    const double cx = declare_parameter<double>("camera_offset_x", 0.12);
    const double cy = declare_parameter<double>("camera_offset_y", 0.0);
    const double cz = declare_parameter<double>("camera_offset_z", 0.30);
    const double pitch = declare_parameter<double>("camera_pitch_deg", 45.0) * M_PI / 180.0;
    const double yaw = declare_parameter<double>("camera_yaw_deg", 0.0) * M_PI / 180.0;
    // ---- tags
    auto pub_ids = declare_parameter<std::vector<int64_t>>("published_tag_ids", std::vector<int64_t>{});
    object_tag_size_ = declare_parameter<double>("object_tag_size_m", 0.08);
    auto loc_ids = declare_parameter<std::vector<int64_t>>("localization_tag_ids", {20, 21, 22, 23});
    auto loc_x = declare_parameter<std::vector<double>>("localization_tag_x", {0.6, 2.4, 0.6, 2.4});
    auto loc_y = declare_parameter<std::vector<double>>("localization_tag_y", {0.6, 0.6, 1.4, 1.4});
    loc_tag_size_ = declare_parameter<double>("localization_tag_size_m", 0.10);
    // ---- init pose
    init_max_age_ = declare_parameter<double>("init_max_age_s", 0.5);
    init_max_residual_ = declare_parameter<double>("init_max_residual_m", 0.05);
    publish_initialpose_ = declare_parameter<bool>("publish_initialpose", true);

    if (K.size() != 9) {
      throw std::runtime_error("camera_matrix must have 9 values");
    }
    K_ = cv::Mat(3, 3, CV_64F, K.data()).clone();
    D_ = cv::Mat(1, static_cast<int>(D.size()), CV_64F, D.data()).clone();
    if (fisheye_ && D.size() != 4) {
      throw std::runtime_error("fisheye: dist_coeffs must have 4 values (k1..k4)");
    }
    dict_ = cv::aruco::getPredefinedDictionary(
      static_cast<cv::aruco::PREDEFINED_DICTIONARY_NAME>(dict_id));
    det_params_ = cv::aruco::DetectorParameters::create();
    det_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;

    for (auto id : pub_ids) {published_.insert(static_cast<int>(id));}
    if (loc_ids.size() != loc_x.size() || loc_ids.size() != loc_y.size()) {
      throw std::runtime_error("localization_tag_ids / _x / _y must have the same length");
    }
    for (size_t i = 0; i < loc_ids.size(); ++i) {
      table_[static_cast<int>(loc_ids[i])] = {loc_x[i], loc_y[i]};
    }

    // robot_frame -> camera optical frame (x right, y down, z forward: the
    // frame solvePnP returns tag poses in).
    tf2::Quaternion q_mount;
    q_mount.setRPY(0.0, pitch, yaw);
    const tf2::Transform base_T_link(q_mount, tf2::Vector3(cx, cy, cz));
    const tf2::Transform link_T_optical(tf2::Quaternion(-0.5, 0.5, -0.5, 0.5), tf2::Vector3(0, 0, 0));
    base_T_optical_ = base_T_link * link_T_optical;

    pub_tags_ = create_publisher<aruco_interfaces::msg::DetectedTagArray>("~/tags", 10);
    pub_initialpose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10);
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
      camera_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ArucoNode::on_image, this, std::placeholders::_1));
    srv_init_ = create_service<aruco_interfaces::srv::InitPose>(
      "~/init_pose",
      std::bind(&ArucoNode::on_init_pose, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(), "aruco_node: image=%s, %zu published tag ids (%s), %zu table tags",
      camera_topic_.c_str(), published_.size(),
      published_.empty() ? "all non-table tags" : "filtered", table_.size());
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv::Mat gray;
    try {
      gray = cv_bridge::toCvShare(msg, "mono8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
      return;
    }

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(gray, dict_, corners, ids, det_params_);

    aruco_interfaces::msg::DetectedTagArray out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = robot_frame_;
    std::vector<Seen2D> table_seen;

    for (size_t i = 0; i < ids.size(); ++i) {
      const int id = ids[i];
      const bool is_table = table_.count(id) > 0;
      const bool is_published = published_.empty() ? !is_table : published_.count(id) > 0;
      if (!is_table && !is_published) {continue;}

      tf2::Transform base_T_tag;
      double reproj_px = 0.0;
      if (!solve_tag(corners[i], is_table ? loc_tag_size_ : object_tag_size_, base_T_tag, reproj_px)) {
        continue;
      }
      if (is_table) {
        table_seen.push_back({id, base_T_tag.getOrigin().x(), base_T_tag.getOrigin().y()});
      }
      if (is_published) {
        aruco_interfaces::msg::DetectedTag tag;
        tag.tag_id = static_cast<uint32_t>(id);
        const auto & p = base_T_tag.getOrigin();
        const auto q = base_T_tag.getRotation();
        tag.tag_pose.position.x = p.x();
        tag.tag_pose.position.y = p.y();
        tag.tag_pose.position.z = p.z();
        tag.tag_pose.orientation.x = q.x();
        tag.tag_pose.orientation.y = q.y();
        tag.tag_pose.orientation.z = q.z();
        tag.tag_pose.orientation.w = q.w();
        tag.confidence = static_cast<float>(std::exp(-reproj_px / 2.0));  // 1 at 0 px, ~0.37 at 2 px
        out.tags.push_back(tag);
      }
    }
    pub_tags_->publish(out);

    // Keep the newest frame that shows >= 2 different table tags for ~/init_pose.
    std::map<int, Seen2D> uniq;
    for (const auto & s : table_seen) {uniq.emplace(s.id, s);}
    if (uniq.size() >= 2) {
      last_table_.clear();
      for (const auto & kv : uniq) {last_table_.push_back(kv.second);}
      last_table_stamp_ = now();
    }
  }

  // Tag pose in robot_frame from its 4 image corners.
  bool solve_tag(
    const std::vector<cv::Point2f> & img, double size, tf2::Transform & base_T_tag,
    double & reproj_px)
  {
    const float h = static_cast<float>(size / 2.0);
    // IPPE_SQUARE corner order: top-left, top-right, bottom-right, bottom-left
    const std::vector<cv::Point3f> obj = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
    std::vector<cv::Point2f> pts = img;
    cv::Mat dist = D_;
    if (fisheye_) {
      cv::fisheye::undistortPoints(img, pts, K_, D_, cv::noArray(), K_);
      dist = cv::Mat::zeros(1, 5, CV_64F);
    }
    cv::Mat rvec, tvec;
    if (!cv::solvePnP(obj, pts, K_, dist, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE)) {
      return false;
    }
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, K_, dist, proj);
    double se = 0.0;
    for (size_t k = 0; k < proj.size(); ++k) {
      const double dx = proj[k].x - pts[k].x, dy = proj[k].y - pts[k].y;
      se += dx * dx + dy * dy;
    }
    reproj_px = std::sqrt(se / static_cast<double>(proj.size()));

    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const tf2::Matrix3x3 rot(
      R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
      R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
      R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
    tf2::Quaternion q;
    rot.getRotation(q);
    const tf2::Transform optical_T_tag(
      q, tf2::Vector3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    base_T_tag = base_T_optical_ * optical_T_tag;
    return true;
  }

  // 2D rigid fit (robot frame -> map) on the table tags' centres. Uses tag
  // positions only, not each tag's own rotation, so it is immune to the
  // planar-marker pose ambiguity that made single-tag yaw unreliable.
  void on_init_pose(
    const std::shared_ptr<aruco_interfaces::srv::InitPose::Request> req,
    std::shared_ptr<aruco_interfaces::srv::InitPose::Response> res)
  {
    const double max_age = req->max_age_s > 0.0f ? req->max_age_s : init_max_age_;
    if (last_table_.size() < 2) {
      res->success = false;
      res->message = "fewer than 2 table tags seen together so far";
      return;
    }
    const double age = (now() - last_table_stamp_).seconds();
    if (age > max_age) {
      res->success = false;
      res->message = "last frame with 2 table tags is " + std::to_string(age) + " s old";
      return;
    }

    const size_t n = last_table_.size();
    double bcx = 0, bcy = 0, wcx = 0, wcy = 0;
    for (const auto & s : last_table_) {
      const auto & w = table_.at(s.id);
      bcx += s.x; bcy += s.y; wcx += w.x; wcy += w.y;
    }
    bcx /= n; bcy /= n; wcx /= n; wcy /= n;
    double sdot = 0, scross = 0;
    for (const auto & s : last_table_) {
      const auto & w = table_.at(s.id);
      const double bx = s.x - bcx, by = s.y - bcy, wx = w.x - wcx, wy = w.y - wcy;
      sdot += bx * wx + by * wy;
      scross += bx * wy - by * wx;
    }
    const double yaw = std::atan2(scross, sdot);
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double tx = wcx - (c * bcx - s * bcy);
    const double ty = wcy - (s * bcx + c * bcy);

    double se = 0.0;
    for (const auto & o : last_table_) {
      const auto & w = table_.at(o.id);
      const double ex = c * o.x - s * o.y + tx - w.x, ey = s * o.x + c * o.y + ty - w.y;
      se += ex * ex + ey * ey;
      res->tag_ids.push_back(o.id);
    }
    res->residual_m = static_cast<float>(std::sqrt(se / static_cast<double>(n)));
    if (res->residual_m > init_max_residual_) {
      res->success = false;
      res->message = "tags disagree: residual " + std::to_string(res->residual_m) +
        " m > init_max_residual_m (wrong table positions or bad extrinsics?)";
      return;
    }

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    res->pose.header.stamp = last_table_stamp_;
    res->pose.header.frame_id = "map";
    res->pose.pose.position.x = tx;
    res->pose.pose.position.y = ty;
    res->pose.pose.orientation.x = q.x();
    res->pose.pose.orientation.y = q.y();
    res->pose.pose.orientation.z = q.z();
    res->pose.pose.orientation.w = q.w();
    res->success = true;
    res->message = "pose from " + std::to_string(n) + " table tags";

    if (publish_initialpose_) {
      geometry_msgs::msg::PoseWithCovarianceStamped ip;
      ip.header = res->pose.header;
      ip.pose.pose = res->pose.pose;
      const double var_xy = std::max(1e-4, static_cast<double>(res->residual_m * res->residual_m));
      ip.pose.covariance[0] = var_xy;
      ip.pose.covariance[7] = var_xy;
      ip.pose.covariance[35] = 0.01;
      pub_initialpose_->publish(ip);
    }
    RCLCPP_INFO(
      get_logger(), "init_pose: x=%.3f y=%.3f yaw=%.3f from %zu tags (residual %.3f m)",
      tx, ty, yaw, n, res->residual_m);
  }

  std::string camera_topic_, robot_frame_;
  bool fisheye_ = false;
  cv::Mat K_, D_;
  cv::Ptr<cv::aruco::Dictionary> dict_;
  cv::Ptr<cv::aruco::DetectorParameters> det_params_;
  tf2::Transform base_T_optical_;
  std::set<int> published_;
  std::map<int, TablePose> table_;
  double object_tag_size_ = 0.08, loc_tag_size_ = 0.10;
  double init_max_age_ = 0.5, init_max_residual_ = 0.05;
  bool publish_initialpose_ = true;
  std::vector<Seen2D> last_table_;
  rclcpp::Time last_table_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<aruco_interfaces::msg::DetectedTagArray>::SharedPtr pub_tags_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_initialpose_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Service<aruco_interfaces::srv::InitPose>::SharedPtr srv_init_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArucoNode>());
  rclcpp::shutdown();
  return 0;
}
