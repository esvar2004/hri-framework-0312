/**
 * ORB-SLAM3 Python Binding
 * Minimal wrapper for real-time SLAM processing
 */

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "MapPoint.h"
#include "Tracking.h"
#include "ImuTypes.h"

#include <opencv2/core/core.hpp>
#include <Eigen/Dense>

namespace py = pybind11;

class ORBSLAMPython {
public:
    ORBSLAMPython(const std::string& vocab_path,
                  const std::string& settings_path,
                  int sensor_type = 0)  // 0 = MONOCULAR
    {
        ORB_SLAM3::System::eSensor sensor;
        if (sensor_type == 0) {
            sensor = ORB_SLAM3::System::MONOCULAR;
        } else if (sensor_type == 1) {
            sensor = ORB_SLAM3::System::STEREO;
        } else if (sensor_type == 2) {
            sensor = ORB_SLAM3::System::RGBD;
        } else if (sensor_type == 3) {
            sensor = ORB_SLAM3::System::IMU_STEREO;
        } else if (sensor_type == 4) {
            sensor = ORB_SLAM3::System::IMU_MONOCULAR;
        } else {
            sensor = ORB_SLAM3::System::MONOCULAR;
        }

        // Initialize ORB-SLAM3 system
        slam_ = new ORB_SLAM3::System(vocab_path, settings_path, sensor, false);
    }

    ~ORBSLAMPython() {
        if (slam_) {
            slam_->Shutdown();
            delete slam_;
            slam_ = nullptr;
        }
    }

    // Process monocular frame and return camera pose
    py::dict process_image_mono(py::array_t<uint8_t> image, double timestamp) {
        py::buffer_info buf = image.request();

        if (buf.ndim != 2 && buf.ndim != 3) {
            throw std::runtime_error("Image must be 2D (grayscale) or 3D (BGR)");
        }

        // Convert numpy array to cv::Mat
        cv::Mat cv_image;
        if (buf.ndim == 2) {
            // Grayscale
            cv_image = cv::Mat(buf.shape[0], buf.shape[1], CV_8UC1, buf.ptr);
        } else {
            // BGR
            cv_image = cv::Mat(buf.shape[0], buf.shape[1], CV_8UC3, buf.ptr);
        }

        // Make a copy to avoid memory issues
        cv::Mat image_copy = cv_image.clone();

        // Track the frame
        Sophus::SE3f Tcw = slam_->TrackMonocular(image_copy, timestamp);

        // Extract pose (camera position and orientation)
        Eigen::Matrix3f rotation = Tcw.rotationMatrix();
        Eigen::Vector3f translation = Tcw.translation();

        // Convert rotation matrix to quaternion
        Eigen::Quaternionf q(rotation);

        // Return as Python dictionary
        py::dict result;
        result["timestamp"] = timestamp;
        result["tx"] = translation(0);
        result["ty"] = translation(1);
        result["tz"] = translation(2);
        result["qx"] = q.x();
        result["qy"] = q.y();
        result["qz"] = q.z();
        result["qw"] = q.w();
        result["tracking_state"] = slam_->GetTrackingState();

        return result;
    }

    // Process stereo frame pair and return camera pose
    py::dict process_image_stereo(py::array_t<uint8_t> image_left,
                                   py::array_t<uint8_t> image_right,
                                   double timestamp) {
        py::buffer_info buf_left = image_left.request();
        py::buffer_info buf_right = image_right.request();

        if (buf_left.ndim != 2 && buf_left.ndim != 3) {
            throw std::runtime_error("Left image must be 2D (grayscale) or 3D (BGR)");
        }
        if (buf_right.ndim != 2 && buf_right.ndim != 3) {
            throw std::runtime_error("Right image must be 2D (grayscale) or 3D (BGR)");
        }

        // Convert numpy arrays to cv::Mat
        cv::Mat cv_image_left, cv_image_right;

        // Left image
        if (buf_left.ndim == 2) {
            cv_image_left = cv::Mat(buf_left.shape[0], buf_left.shape[1], CV_8UC1, buf_left.ptr);
        } else {
            cv_image_left = cv::Mat(buf_left.shape[0], buf_left.shape[1], CV_8UC3, buf_left.ptr);
        }

        // Right image
        if (buf_right.ndim == 2) {
            cv_image_right = cv::Mat(buf_right.shape[0], buf_right.shape[1], CV_8UC1, buf_right.ptr);
        } else {
            cv_image_right = cv::Mat(buf_right.shape[0], buf_right.shape[1], CV_8UC3, buf_right.ptr);
        }

        // Make copies to avoid memory issues
        cv::Mat left_copy = cv_image_left.clone();
        cv::Mat right_copy = cv_image_right.clone();

        // Track the stereo frame
        Sophus::SE3f Tcw = slam_->TrackStereo(left_copy, right_copy, timestamp);

        // Extract pose (camera position and orientation)
        Eigen::Matrix3f rotation = Tcw.rotationMatrix();
        Eigen::Vector3f translation = Tcw.translation();

        // Convert rotation matrix to quaternion
        Eigen::Quaternionf q(rotation);

        // Return as Python dictionary
        py::dict result;
        result["timestamp"] = timestamp;
        result["tx"] = translation(0);
        result["ty"] = translation(1);
        result["tz"] = translation(2);
        result["qx"] = q.x();
        result["qy"] = q.y();
        result["qz"] = q.z();
        result["qw"] = q.w();
        result["tracking_state"] = slam_->GetTrackingState();

        return result;
    }

    // Process stereo frame pair with IMU data and return camera pose
    py::dict process_image_stereo_inertial(py::array_t<uint8_t> image_left,
                                            py::array_t<uint8_t> image_right,
                                            double timestamp,
                                            py::list imu_data) {
        py::buffer_info buf_left = image_left.request();
        py::buffer_info buf_right = image_right.request();

        if (buf_left.ndim != 2 && buf_left.ndim != 3) {
            throw std::runtime_error("Left image must be 2D (grayscale) or 3D (BGR)");
        }
        if (buf_right.ndim != 2 && buf_right.ndim != 3) {
            throw std::runtime_error("Right image must be 2D (grayscale) or 3D (BGR)");
        }

        // Convert numpy arrays to cv::Mat
        cv::Mat cv_image_left, cv_image_right;

        if (buf_left.ndim == 2) {
            cv_image_left = cv::Mat(buf_left.shape[0], buf_left.shape[1], CV_8UC1, buf_left.ptr);
        } else {
            cv_image_left = cv::Mat(buf_left.shape[0], buf_left.shape[1], CV_8UC3, buf_left.ptr);
        }

        if (buf_right.ndim == 2) {
            cv_image_right = cv::Mat(buf_right.shape[0], buf_right.shape[1], CV_8UC1, buf_right.ptr);
        } else {
            cv_image_right = cv::Mat(buf_right.shape[0], buf_right.shape[1], CV_8UC3, buf_right.ptr);
        }

        cv::Mat left_copy = cv_image_left.clone();
        cv::Mat right_copy = cv_image_right.clone();

        // Convert IMU data list to vector<IMU::Point>
        // Each element: [timestamp, gx, gy, gz, ax, ay, az]
        std::vector<ORB_SLAM3::IMU::Point> imu_points;
        for (auto item : imu_data) {
            py::list row = item.cast<py::list>();
            if (py::len(row) != 7) {
                throw std::runtime_error("Each IMU measurement must have 7 elements: [t, gx, gy, gz, ax, ay, az]");
            }
            double t  = row[0].cast<double>();
            float gx  = row[1].cast<float>();
            float gy  = row[2].cast<float>();
            float gz  = row[3].cast<float>();
            float ax  = row[4].cast<float>();
            float ay  = row[5].cast<float>();
            float az  = row[6].cast<float>();

            imu_points.push_back(ORB_SLAM3::IMU::Point(ax, ay, az, gx, gy, gz, t));
        }

        // Track stereo with IMU
        Sophus::SE3f Tcw = slam_->TrackStereo(left_copy, right_copy, timestamp, imu_points);

        // Extract pose
        Eigen::Matrix3f rotation = Tcw.rotationMatrix();
        Eigen::Vector3f translation = Tcw.translation();
        Eigen::Quaternionf q(rotation);

        py::dict result;
        result["timestamp"] = timestamp;
        result["tx"] = translation(0);
        result["ty"] = translation(1);
        result["tz"] = translation(2);
        result["qx"] = q.x();
        result["qy"] = q.y();
        result["qz"] = q.z();
        result["qw"] = q.w();
        result["tracking_state"] = slam_->GetTrackingState();

        return result;
    }

    void shutdown() {
        if (slam_) {
            slam_->Shutdown();
            delete slam_;
            slam_ = nullptr;
        }
    }

    void save_atlas() {
        if (slam_) {
            slam_->SaveAtlas(1);  // 1 = BINARY_FILE
        }
    }

    void reset() {
        if (slam_) {
            slam_->Reset();
        }
    }

    // Get timestamps of all keyframes in the current map
    py::list get_keyframe_timestamps() {
        py::list result;
        if (!slam_) return result;

        std::vector<ORB_SLAM3::KeyFrame*> allKFs = slam_->GetAllKeyFrames();
        for (auto* pKF : allKFs) {
            if (pKF && !pKF->isBad()) {
                result.append(pKF->mTimeStamp);
            }
        }
        return result;
    }

    void activate_localization_mode() {
        if (slam_) slam_->ActivateLocalizationMode();
    }

    void deactivate_localization_mode() {
        if (slam_) slam_->DeactivateLocalizationMode();
    }

    int get_tracking_state() {
        if (slam_) {
            return slam_->GetTrackingState();
        }
        return -1;
    }

    // Get all map points as list of [x, y, z]
    py::list get_all_map_points() {
        py::list result;
        if (!slam_) return result;

        std::vector<ORB_SLAM3::MapPoint*> allMP = slam_->GetAllMapPoints();
        for (auto* pMP : allMP) {
            if (pMP && !pMP->isBad()) {
                Eigen::Vector3f p = pMP->GetWorldPos();
                py::list point;
                point.append((float)p(0));
                point.append((float)p(1));
                point.append((float)p(2));
                result.append(point);
            }
        }
        return result;
    }

    // Get tracked map points (visible in current frame) as list of [x, y, z]
    py::list get_tracked_map_points() {
        py::list result;
        if (!slam_) return result;

        std::vector<ORB_SLAM3::MapPoint*> trackedMP = slam_->GetTrackedMapPoints();
        for (auto* pMP : trackedMP) {
            if (pMP && !pMP->isBad()) {
                Eigen::Vector3f p = pMP->GetWorldPos();
                py::list point;
                point.append((float)p(0));
                point.append((float)p(1));
                point.append((float)p(2));
                result.append(point);
            }
        }
        return result;
    }

private:
    ORB_SLAM3::System* slam_;
};


PYBIND11_MODULE(orbslam3, m) {
    m.doc() = "ORB-SLAM3 Python Binding for Real-Time SLAM";

    py::class_<ORBSLAMPython>(m, "System")
        .def(py::init<const std::string&, const std::string&, int>(),
             py::arg("vocab_path"),
             py::arg("settings_path"),
             py::arg("sensor_type") = 0,
             "Initialize ORB-SLAM3 System\n"
             "Args:\n"
             "    vocab_path: Path to ORBvoc.txt\n"
             "    settings_path: Path to camera calibration YAML\n"
             "    sensor_type: 0=MONOCULAR, 1=STEREO, 2=RGBD, 3=IMU_STEREO, 4=IMU_MONOCULAR (default: 0)")
        .def("process_image_mono", &ORBSLAMPython::process_image_mono,
             py::arg("image"),
             py::arg("timestamp"),
             "Process a monocular frame\n"
             "Args:\n"
             "    image: numpy array (H, W) or (H, W, 3)\n"
             "    timestamp: Frame timestamp in seconds\n"
             "Returns:\n"
             "    dict with keys: timestamp, tx, ty, tz, qx, qy, qz, qw, tracking_state")
        .def("process_image_stereo", &ORBSLAMPython::process_image_stereo,
             py::arg("image_left"),
             py::arg("image_right"),
             py::arg("timestamp"),
             "Process a stereo frame pair\n"
             "Args:\n"
             "    image_left: numpy array (H, W) or (H, W, 3) - left camera image\n"
             "    image_right: numpy array (H, W) or (H, W, 3) - right camera image\n"
             "    timestamp: Frame timestamp in seconds\n"
             "Returns:\n"
             "    dict with keys: timestamp, tx, ty, tz, qx, qy, qz, qw, tracking_state")
        .def("process_image_stereo_inertial", &ORBSLAMPython::process_image_stereo_inertial,
             py::arg("image_left"),
             py::arg("image_right"),
             py::arg("timestamp"),
             py::arg("imu_data"),
             "Process a stereo frame pair with IMU measurements\n"
             "Args:\n"
             "    image_left: numpy array (H, W) or (H, W, 3)\n"
             "    image_right: numpy array (H, W) or (H, W, 3)\n"
             "    timestamp: Frame timestamp in seconds\n"
             "    imu_data: list of [timestamp, gx, gy, gz, ax, ay, az]\n"
             "Returns:\n"
             "    dict with keys: timestamp, tx, ty, tz, qx, qy, qz, qw, tracking_state")
        .def("shutdown", &ORBSLAMPython::shutdown,
             "Shutdown SLAM system")
        .def("save_atlas", &ORBSLAMPython::save_atlas,
             "Save current map atlas to disk (binary format)")
        .def("reset", &ORBSLAMPython::reset,
             "Reset SLAM system")
        .def("get_tracking_state", &ORBSLAMPython::get_tracking_state,
             "Get current tracking state\n"
             "Returns:\n"
             "    -1: SYSTEM_NOT_READY\n"
             "     0: NO_IMAGES_YET\n"
             "     1: NOT_INITIALIZED\n"
             "     2: OK\n"
             "     3: RECENTLY_LOST\n"
             "     4: LOST")
        .def("get_all_map_points", &ORBSLAMPython::get_all_map_points,
             "Get all map points in the current map\n"
             "Returns:\n"
             "    list of [x, y, z] coordinates in world frame")
        .def("get_tracked_map_points", &ORBSLAMPython::get_tracked_map_points,
             "Get map points visible in the current frame\n"
             "Returns:\n"
             "    list of [x, y, z] coordinates in world frame")
        .def("get_keyframe_timestamps", &ORBSLAMPython::get_keyframe_timestamps,
             "Get timestamps of all keyframes in the current map\n"
             "Returns:\n"
             "    list of float timestamps")
        .def("activate_localization_mode", &ORBSLAMPython::activate_localization_mode,
             "Switch to localization-only mode (track against loaded map, no new mapping)")
        .def("deactivate_localization_mode", &ORBSLAMPython::deactivate_localization_mode,
             "Switch back to full SLAM mode (mapping + tracking)");

    // Sensor type constants
    m.attr("MONOCULAR") = 0;
    m.attr("STEREO") = 1;
    m.attr("RGBD") = 2;
    m.attr("IMU_STEREO") = 3;
    m.attr("IMU_MONOCULAR") = 4;
}
