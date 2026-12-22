// Synthetic GNSS experiment for the IROS 2026 extension.
//
// The public demo has no GNSS data. This program loads the authors' real camera, LiDAR and radar
// measurements, solves them, and then SIMULATES the three RTK antennas of the calibration target: a
// known INS pose and a known vehicle pose in UTM give latitude/longitude/altitude of every antenna,
// with Gaussian noise. The upstream NavSatToInsFrame turns the fixes into INS-frame measurements and
// the upstream SensorCalib solves everything jointly. The recovered poses are compared with the truth.
//
// Usage: gnss_sim <measurements.bin> <board_config.yaml> <number of seeds>
// First output block: what the measurement file contains.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>
#include <GeographicLib/UTMUPS.hpp>

#include "core/sensor_calib.h"
#include "core/sensors/cartesian_3d.h"
#include "core/sensors/image_2d.h"
#include "core/sensors/polar_3d.h"
#include "navsat_to_ins_frame.h"

namespace
{
const std::string LIDAR = "sensor/lidar/vls128_roof";
const std::string INS = "sensor/ins/oxts";
const std::string UTM = "local_utm";
const std::string BOARD = "hole_board";
constexpr double DEG = M_PI / 180.0;

Eigen::Isometry3d toIso(const Pose& p)
{
    return Eigen::Translation3d(p.translation) * Eigen::Isometry3d(p.rotation);
}

Pose toPose(const Eigen::Isometry3d& t)
{
    Pose p;
    p.translation = t.translation();
    p.rotation = Eigen::Quaterniond(t.rotation());
    return p;
}

Eigen::Isometry3d makePose(double x, double y, double z, double roll, double pitch, double yaw)
{
    return Eigen::Translation3d(x, y, z) *
           Eigen::Isometry3d(Eigen::AngleAxisd(yaw * DEG, Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(pitch * DEG, Eigen::Vector3d::UnitY()) *
                             Eigen::AngleAxisd(roll * DEG, Eigen::Vector3d::UnitX()));
}

struct Error
{
    double metres;
    double degrees;
};

Error poseError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
{
    return {(a.translation() - b.translation()).norm(),
            Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle() / DEG};
}

// Read-only access to the recorded measurements for the summary
template<typename Base>
struct Peek : Base
{
    static const auto& measurements(const Base& sensor)
    {
        return sensor.*(&Peek::measurements_);
    }
};

template<typename Base>
bool summarise(const Sensor& sensor, int points_per_detection)
{
    const auto* typed = dynamic_cast<const Base*>(&sensor);
    if (typed == nullptr)
        return false;
    std::size_t snapshots = 0;
    std::size_t with_target = 0;
    std::size_t points = 0;
    std::size_t poses_seen = 0;
    for (const auto& index_elem : Peek<Base>::measurements(*typed))
    {
        bool seen = false;
        for (const auto& measurement : index_elem.second)
        {
            ++snapshots;
            std::size_t n = 0;
            for (const auto& board : measurement.detections)
                n += board.second.size();
            with_target += n > 0;
            points += n * points_per_detection;
            seen = seen || n > 0;
        }
        poses_seen += seen;
    }
    std::cout << "[file] " << sensor.frame_id_ << ": seen in " << poses_seen << " board poses, " << with_target << "/"
              << snapshots << " snapshots, " << points << " reference points; optimise xyzR "
              << sensor.optimize_pose_.optimize_translation_x << sensor.optimize_pose_.optimize_translation_y
              << sensor.optimize_pose_.optimize_translation_z << sensor.optimize_pose_.optimize_rotation << "\n";
    return true;
}

std::map<std::string, Eigen::Vector3d> loadAntennas(const std::string& path)
{
    std::map<std::string, Eigen::Vector3d> antennas;
    const YAML::Node root = YAML::LoadFile(path);
    for (const auto& board : root["boards"])
        for (const auto& antenna : board["gnss_antennas"])
            antennas[antenna["id"].as<std::string>()] =
                Eigen::Vector3d(antenna["x"].as<double>(), antenna["y"].as<double>(), antenna["z"].as<double>());
    return antennas;
}

std::unique_ptr<Cartesian3D> makeGnss(const std::string& frame)
{
    return std::make_unique<Cartesian3D>(frame,
                                         CartesianCoordinate(0.01, 0.01, 0.02), // sensor_config_touareg_utm.yaml
                                         "gnss_antennas",
                                         "gnss_antennas",
                                         VisualizationMarkerType::Sphere);
}

// Repeatability on the real measurements: even against odd board poses (information only, no limit)
void splitHalf(const std::string& path)
{
    std::map<FrameID, Pose> half[2];
    for (int parity = 0; parity < 2; ++parity)
    {
        SensorCalib calib;
        if (!calib.loadFromFile(path))
            return;
        calib.initialized_ = true;
        for (const auto& s : calib.sensors_)
            for (int i = 0; i < calib.num_board_poses_; ++i)
            {
                const std::string number = std::to_string(1000 + i).substr(1);
                calib.handleMeasurementUsageRequest(s.first, BOARD + "_" + number + "_00", i % 2 == parity);
            }
        calib.handleSolveRequest();
        std::cout << "[split-half] " << (parity ? "odd" : "even") << " board poses: " << calib.status_msg_ << "\n";
        for (const auto& s : calib.sensors_)
            half[parity][s.first] = s.second->pose_;
    }
    for (const auto& p : half[0])
    {
        if (p.first == LIDAR)
            continue;
        const Eigen::Vector3d d = p.second.translation - half[1].at(p.first).translation;
        const Error e = poseError(toIso(p.second), toIso(half[1].at(p.first)));
        std::cout << "[split-half] " << p.first << ": even - odd xyz " << d.transpose() * 1000 << " mm, rotation "
                  << e.degrees << " deg\n";
    }
}

void printStats(const std::string& name, std::vector<double> v, const std::string& unit)
{
    double mean = 0.0;
    for (const double x : v)
        mean += x / static_cast<double>(v.size());
    std::cout << "[gnss-sim] " << name << ": mean " << mean << ", max " << *std::max_element(v.begin(), v.end()) << " "
              << unit << "\n";
}
} // namespace

int main(int argc, char** argv)
{
    if (argc != 4)
    {
        std::cerr << "usage: gnss_sim <measurements.bin> <board_config.yaml> <seeds>\n";
        return 2;
    }
    const std::map<std::string, Eigen::Vector3d> antennas = loadAntennas(argv[2]);
    const int seeds = std::atoi(argv[3]);

    // Ground truth, chosen freely
    const Eigen::Isometry3d lidar_from_ins = makePose(-1.10, 0.15, -1.30, 0.8, -1.2, 2.5);
    const double lat0 = 48.0800;
    const double lon0 = 11.6400;
    double east0 = 0.0;
    double north0 = 0.0;
    int zone = 0;
    bool north = true;
    GeographicLib::UTMUPS::Forward(lat0, lon0, zone, north, east0, north0);
    const Eigen::Vector3d origin(east0, north0, 550.0);
    const Eigen::Isometry3d utm_from_lidar = makePose(3.0, -2.0, 2.1, 0.5, 1.0, 37.0); // local UTM frame

    splitHalf(argv[1]);

    std::vector<double> ins_m, ins_deg, utm_m, utm_deg;
    std::map<FrameID, std::pair<std::vector<double>, std::vector<double>>> shifts;
    bool ok = true;
    for (int seed = 0; seed < seeds; ++seed)
    {
        SensorCalib calib;
        if (!calib.loadFromFile(argv[1]))
        {
            std::cerr << "cannot load " << argv[1] << "\n";
            return 2;
        }
        SensorCalibConfig config = calib.getConfig();
        config.max_measurement_age = 1.0;
        calib.setConfig(config);
        calib.initialized_ = true;
        if (seed == 0)
        {
            std::cout << "[file] reference " << calib.reference_frame_id_ << ", " << calib.num_board_poses_
                      << " board poses\n";
            for (const auto& s : calib.sensors_)
                if (!summarise<Cartesian3D>(*s.second, 1) && !summarise<Image2D>(*s.second, 4))
                    summarise<Polar3D>(*s.second, 1);
        }
        calib.handleSolveRequest();
        std::map<FrameID, Pose> before;
        for (const auto& s : calib.sensors_)
            before[s.first] = s.second->pose_;

        Board& board = calib.boards_.at(BOARD);
        for (const auto& a : antennas)
            board.config_["gnss_antennas"][a.first].pose.translation = a.second;

        std::unique_ptr<Cartesian3D> ins = makeGnss(INS);
        std::unique_ptr<Cartesian3D> utm = makeGnss(UTM);
        // Rough initial INS pose (0.35 m and 7 deg off); the UTM frame starts at identity as upstream does without tf
        ins->pose_ = toPose(lidar_from_ins * makePose(0.2, -0.2, 0.2, 3.0, -3.0, 5.0));

        std::mt19937 rng(static_cast<unsigned>(seed));
        std::normal_distribution<double> gauss(0.0, 1.0);
        for (const auto& pose_elem : board.poses_)
        {
            NavSatToInsFrame converter;
            const Eigen::Isometry3d utm_from_ins = utm_from_lidar * lidar_from_ins;
            const auto toFix = [&](const Eigen::Vector3d& p)
            {
                NavSatToInsFrame::GnssFix fix;
                GeographicLib::UTMUPS::Reverse(
                    zone, north, origin.x() + p.x(), origin.y() + p.y(), fix.latitude, fix.longitude);
                fix.altitude = origin.z() + p.z();
                return fix;
            };
            converter.setSensorFix(toFix(utm_from_ins.translation()));
            const Eigen::Quaterniond q(utm_from_ins.rotation());
            converter.setSensorOrientation(q.x(), q.y(), q.z(), q.w());

            Cartesian3DDetections absolute;
            absolute.stamp_sec = 1.0;
            std::vector<NavSatToInsFrame::ReceiverID> ids;
            for (const auto& a : antennas)
            {
                const auto id = static_cast<NavSatToInsFrame::ReceiverID>(std::stoi(a.first));
                ids.push_back(id);
                Eigen::Vector3d p = utm_from_lidar * toIso(pose_elem.second) * a.second;
                p += Eigen::Vector3d(0.01 * gauss(rng), 0.01 * gauss(rng), 0.02 * gauss(rng));
                converter.setAntennaFix(id, toFix(p));
                absolute.detections[a.first] = p;
            }
            converter.setAntennaIds(ids);
            Cartesian3DDetections relative;
            relative.stamp_sec = 1.0;
            for (const auto& p : converter.computeRelativePoints())
                relative.detections[std::to_string(p.id)] = CartesianCoordinate(p.x, p.y, p.z);

            ins->setDetections(relative);
            utm->setDetections(absolute);
            ins->takeCurrentMeasurement(calib.boards_, pose_elem.first, 1.0, 1.0);
            utm->takeCurrentMeasurement(calib.boards_, pose_elem.first, 1.0, 1.0);
        }
        calib.sensors_[INS] = std::move(ins);
        calib.sensors_[UTM] = std::move(utm);
        calib.handleSolveRequest();

        const Error e_ins = poseError(toIso(calib.sensors_.at(INS)->pose_), lidar_from_ins);
        const Error e_utm = poseError(toIso(calib.sensors_.at(UTM)->pose_).inverse(), utm_from_lidar);
        ins_m.push_back(e_ins.metres);
        ins_deg.push_back(e_ins.degrees);
        utm_m.push_back(e_utm.metres);
        utm_deg.push_back(e_utm.degrees);
        for (const auto& b : before)
        {
            const Error e = poseError(toIso(calib.sensors_.at(b.first)->pose_), toIso(b.second));
            shifts[b.first].first.push_back(e.metres);
            shifts[b.first].second.push_back(e.degrees);
        }
        const bool pass = e_ins.metres <= 0.03 && e_ins.degrees <= 0.2 && e_utm.metres <= 0.03 && e_utm.degrees <= 0.2;
        ok = ok && pass;
        std::cout << "[gnss-sim] seed " << seed << ": INS error " << e_ins.metres * 1000 << " mm " << e_ins.degrees
                  << " deg; LiDAR in UTM error " << e_utm.metres * 1000 << " mm " << e_utm.degrees
                  << " deg; "
                  << calib.status_msg_ << (pass ? "" : "  <-- outside limits") << "\n";
    }
    printStats("INS translation error", ins_m, "m");
    printStats("INS rotation error", ins_deg, "deg");
    printStats("LiDAR in UTM translation error", utm_m, "m");
    printStats("LiDAR in UTM rotation error", utm_deg, "deg");
    for (const auto& shift : shifts)
        if (shift.first != LIDAR)
        {
            printStats("change of " + shift.first + " by adding GNSS, translation", shift.second.first, "m");
            printStats("change of " + shift.first + " by adding GNSS, rotation", shift.second.second, "deg");
        }
    std::cout << "[gnss-sim] RESULT: " << (ok ? "PASS" : "FAIL") << "\n";
    return ok ? 0 : 1;
}
