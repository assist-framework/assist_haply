#pragma once

#include <assist/core/type/Mat.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace assist::haply {

/*!
* \brief Kinematic model of the Haply Inverse3, identified on the device of the lab (30/10/2026)
*
* Upper block turning about a vertical axis (motor a0) and planar five-bar with the two actuated links on the same
* shoulder axis (motors a1, a2). Fitted on the positions given by the Haply service: cursor within 0.011 mm RMS.
* Units: mm and rad, frame of the device itself (z up), before the tilt of the clamp (FRAME, applied by the service).
* Rotating frame of the block: u in the plane of the arms (horizontal), w along the shoulder axis, h = height.
*
* KinematicModel: q = raw angles a0 a1 a2 of the service (deg), then qx qy qz qw if the stylus is there (its measured
* orientation, axes already reordered by Inverse3); theta = the 3 angles of the model, then this orientation, copied.
* The passive links come from pose(). forward: position of the cursor, with the orientation of the stylus if given.
* The mesh k is written in the frame of its body: body(k, theta) is the frame of the body.
*/
struct Inverse3Model : public robot::RobotModel {
    enum Body { COLUMN, BLOCK, ARM_1, PASSIVE_1, ARM_2, PASSIVE_2, ATTACH, NB_BODIES };

    static constexpr double L1 = 140.0007;        // actuated links (shoulder -> elbow)
    static constexpr double L2 = 165.0009;        // passive links (elbow -> distal joint)
    static constexpr double SHOULDER = 186.4522;  // height of the shoulder axis
    static constexpr double C = 24.4999;          // cursor: distance to the rotation axis, opposite side to the arms
    static constexpr double O0 = 88.5341, O1 = -90.0003, O2 = -89.9995;   // offsets of the raw angles (deg)
    // tilt of the clamp, applied by the service to its positions (to fit again when the device is remounted)
    static constexpr double FRAME[4] = {0.025270710, -0.011884066, -0.012806974, 0.999527959};   // x y z w

    unsigned size() const override { return 3; }
    unsigned nbBodies() const override { return NB_BODIES; }

    using robot::RobotModel::thetas;
    std::vector<double> thetas(double const* q, size_t s) const override {
        if (s < 3) return {};
        std::vector<double> t = thetas(q[0], q[1], q[2]);
        if (s >= 7) t.insert(t.end(), q + 3, q + 7);
        return t;
    }

    // RobotModel: q are the angles of the model (theta), not the raw values of the service
    Rigid directModel(const robot::RobotJoints & q) const override {
        return forward(std::vector<double>(q.data(), q.data() + q.size()));
    }

    // closed loop: no transformation link by link, use body
    Rigid getLinkTransformation(unsigned, double) const override { return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1)); }

    // not identified: no limit
    std::tuple<double,double> getJointLimit(int) const override {
        return std::make_tuple(-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
    }

    std::vector<std::string> ikMethods() const override { return {"analytic"}; }

    // Closed form, position of the cursor only: 3 motors. q: the previous angles of the model, then the solution closest
    // to them (the orientation of the stylus stays in q, it is measured). false: out of reach, q unchanged
    bool inverseModel(const Rigid & target, robot::RobotJoints & q) const override {
        std::array<double, 3> previous{};
        if ((unsigned) q.size() >= 3) for (unsigned i = 0; i < 3; i++) previous[i] = q[i];

        const Vec3d p = target.getCenter();
        const double squared = p[0] * p[0] + p[1] * p[1] - C * C;
        if (squared < 0) return false;

        bool found = false;
        double bestDistance = 0;
        std::array<double, 3> best{};
        const double height = p[2] - SHOULDER;
        // the block can face the target or turn its back to it, with the arms on the other side
        for (const double u : {std::sqrt(squared), -std::sqrt(squared)}) {
            const double r = std::sqrt(u * u + height * height);
            const double c = (L1 * L1 + r * r - L2 * L2) / (2 * L1 * r);
            if (std::abs(c) > 1) continue;
            const double phi = std::atan2(height, u), al = std::acos(c);
            const double psi = std::atan2(p[1], p[0]) - std::atan2(-u, -C);
            for (const double side : {1.0, -1.0}) {   // the two arms exchanged
                std::array<double, 3> t{psi, phi + side * al, phi - side * al};
                t[0] += 2 * M_PI * std::round((previous[0] - t[0]) / (2 * M_PI));
                // the half angles of pose() need the two arms to turn together
                const double turns = 2 * M_PI * std::round((previous[1] + previous[2] - t[1] - t[2]) / (4 * M_PI));
                t[1] += turns;
                t[2] += turns;
                double distance = 0;
                for (unsigned i = 0; i < 3; i++) distance += (t[i] - previous[i]) * (t[i] - previous[i]);
                if (!found || distance < bestDistance) { found = true; bestDistance = distance; best = t; }
            }
        }
        if (!found) return false;
        if ((unsigned) q.size() < 3) q = robot::RobotJoints(Eigen::VectorXd::Zero(3));
        for (unsigned i = 0; i < 3; i++) q[i] = best[i];
        return true;
    }

    Rigid forward(const std::vector<double> & theta) const {
        const Quat orientation = theta.size() >= 7 ? Quat(theta[3], theta[4], theta[5], theta[6]) : Quat(0, 0, 0, 1);
        return Rigid(cursor(theta), orientation);
    }

    Rigid body(unsigned k, const std::vector<double> & theta) const override {
        const Pose p = pose(theta);
        const Vec3d z(0, 0, 1);
        const Vec3d S = p.point(0, 0, SHOULDER), E1 = p.point(p.E1[0], 0, p.E1[1]),
                    E2 = p.point(p.E2[0], 0, p.E2[1]), D = p.point(p.D[0], 0, p.D[1]);
        switch (k) {
            case COLUMN:    return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1));
            case BLOCK:     return frame(Vec3d(0, 0, 0), p.eu, z);
            case ARM_1:     return frame(S, E1 - S, p.ew);
            case PASSIVE_1: return frame(E1, D - E1, p.ew);
            case ARM_2:     return frame(S, E2 - S, p.ew);
            case PASSIVE_2: return frame(E2, D - E2, p.ew);
            case ATTACH:    return frame(D, p.eu, z);
            default:        return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1));
        }
    }

    static Rigid frame(const Vec3d & origin, const Vec3d & x, const Vec3d & z) {
        const Vec3d X = x / x.norm(), Z = z / z.norm(), Y = cross(Z, X);
        Mat3x3d R(Mat3x3d::Line(X[0], Y[0], Z[0]), Mat3x3d::Line(X[1], Y[1], Z[1]), Mat3x3d::Line(X[2], Y[2], Z[2]));
        Quat q;
        q.fromMatrix(R);
        q.normalize();
        return Rigid(origin, q);
    }

    /// angles of the model (rad): rotation of the block, then the two actuated links, from the raw angles (deg)
    static std::vector<double> thetas(double a0, double a1, double a2) {
        const double d = M_PI / 180.0;
        return {(a0 + O0) * d + M_PI, M_PI - (a1 + O1) * d, M_PI - (a2 + O2) * d};
    }

    /// joints of the arms in the plane of the arms (u, h), from the angles of the model
    struct Pose {
        Vec3d eu, ew;                  // horizontal axes of the block (in the plane of the arms, along the shoulder)
        double E1[2], E2[2], D[2];     // elbows of the arms of a1 and a2, distal joint
        Vec3d point(double u, double w, double h) const { return eu * u + ew * w + Vec3d(0, 0, h); }
    };

    static Pose pose(const std::vector<double> & theta) {
        Pose p;
        const double psi = theta[0], t1 = theta[1], t2 = theta[2];
        const double phi = (t1 + t2) / 2, al = (t1 - t2) / 2;
        const double r = L1 * std::cos(al) + std::sqrt(std::max(L2 * L2 - std::pow(L1 * std::sin(al), 2), 0.0));
        p.eu = Vec3d(std::sin(psi), -std::cos(psi), 0);
        p.ew = Vec3d(std::cos(psi), std::sin(psi), 0);
        p.E1[0] = L1 * std::cos(t1); p.E1[1] = SHOULDER + L1 * std::sin(t1);
        p.E2[0] = L1 * std::cos(t2); p.E2[1] = SHOULDER + L1 * std::sin(t2);
        p.D[0] = r * std::cos(phi);  p.D[1] = SHOULDER + r * std::sin(phi);
        return p;
    }

    /// cursor (mm, frame of the device, before the tilt of the clamp)
    static Vec3d cursor(const std::vector<double> & theta) {
        const Pose p = pose(theta);
        return p.point(p.D[0], -C, p.D[1]);
    }
};

} // namespace assist::haply
