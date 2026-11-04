#pragma once

#include <assist/gl/visual/VisualModel.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Mat.h>
#include <assist/core/helper/FileRepository.h>
#include <assist/robot/models/ProductOfExponentials.h>
#include <assist/haply/Inverse3.h>
#include <assist/haply/Inverse3Model.h>

#include <GL/gl.h>

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace assist::haply {

/*!
* \brief 3D view of an Inverse3: the parts of an OBJ file follow the kinematic model (Inverse3Model)
*
* The OBJ (metres, Y up, as exported by Blender) has one named object per part ("o colonne", "o bloc",
* "o bras_1_actionne", "o bras_1_passif", "o bras_2_actionne", "o bras_2_passif", "o attache", "o axe_..."), all in
* place at the pose given in its header ("# reference_angles a0 a1 a2", raw angles of the service in degrees). Each
* part is attached once to its body of the model at that pose; it then follows the `joints` of the block.
* Unknown names turn with the block; "colonne" is fixed.
*/
class Inverse3Viewer : public gl::VisualModel<Inverse3> {
public:
    Params<std::string> d_filename;
    Params<double> d_frameSize;

    Inverse3Viewer(Inverse3 * p)
    : gl::VisualModel<Inverse3>(p)
    , d_filename(_init(std::string("Haply/inverse3.obj"), "filename", "Mesh: OBJ with one named object per part (Haply/inverse3_brut.obj: raw boxes)"))
    , d_frameSize(_init(3.0, "frame_size", "Length of the axes of the end effector (world units, 0 = hidden)"))
    {
        d_filename.add_callback(std::bind(&Inverse3Viewer::load, this));
        load();
    }

    void computeBBox(gl::BoundingBox & res) override {
        Inverse3 * device = getThis();
        const std::vector<double> theta = angles(device);
        for (const Part & part : m_parts) {
            const Rigid F = bodyFrame(part.name, theta);
            for (unsigned i = 0; i < part.positions.size(); i += 10)
                res.include(toWorld(device, F.getCenter() + F.getOrientation().rotate(part.positions[i])));
        }
    }

    void draw(gl::VisualFlags *) override {
        Inverse3 * device = getThis();
        const std::vector<double> theta = angles(device);

        glPushAttrib(GL_ENABLE_BIT);
        glEnable(GL_LIGHTING);
        glEnable(GL_NORMALIZE);   // the model is scaled to the world
        // only positions and normals are given: the other arrays enabled by the GL context must not be read
        glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glDisableClientState(GL_INDEX_ARRAY);
        glDisableClientState(GL_COLOR_ARRAY);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_NORMAL_ARRAY);
        glPushMatrix();
        multiply(Rigid(device->get_world_base_position(), worldRotation(device)));
        const double s = device->get_world_scale() * 0.001;   // mm of the model -> m of the service -> world
        glScaled(s, s, s);
        for (const Part & part : m_parts) {
            const Vec4f c = colour(part.name);
            glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, c.data());
            glPushMatrix();
            multiply(bodyFrame(part.name, theta));
            glVertexPointer(3, GL_DOUBLE, 0, part.positions.data());
            glNormalPointer(GL_DOUBLE, 0, part.normals.data());
            glDrawArrays(GL_TRIANGLES, 0, part.positions.size());
            glPopMatrix();
        }
        glPopMatrix();
        glPopClientAttrib();

        // end effector (x red, y green, z blue)
        const double size = d_frameSize.getValue();
        if (size > 0.0) {
            const Rigid e = device->d_end_effector.getValue();
            const Vec3d c = e.getCenter();
            glDisable(GL_LIGHTING);
            glLineWidth(2);
            glBegin(GL_LINES);
            for (unsigned a = 0; a < 3; a++) {
                Vec3d axis(0, 0, 0);
                axis[a] = size;
                axis = e.getOrientation().rotate(axis);
                glColor3d(a == 0, a == 1, a == 2);
                glVertex3d(c[0], c[1], c[2]);
                glVertex3d(c[0] + axis[0], c[1] + axis[1], c[2] + axis[2]);
            }
            glEnd();
        }
        glPopAttrib();
    }

private:
    struct Part {
        std::string name;
        std::vector<Vec3d> positions, normals;   // in the frame of the body of the part (mm), one entry per corner
    };
    std::vector<Part> m_parts;
    std::vector<double> m_reference;             // angles of the model at the pose of the file

    using PoE = haptics::PoEBase;

    // angles of the model: those of the block, or the pose of the file before the first measure
    std::vector<double> angles(Inverse3 * device) const {
        const std::vector<double> & joints = device->d_joints.getValue();
        return joints.size() == 3 ? joints : m_reference;
    }

    // frame of the device (mm) -> world: same chain as the block (tilt of the clamp, world_to_simu, base, scale)
    static Quat worldRotation(Inverse3 * device) {
        const double * f = Inverse3Model::FRAME;
        return device->get_world_base_orientation() * Inverse3::world_to_simu * Quat(f[0], f[1], f[2], f[3]);
    }
    static Vec3d toWorld(Inverse3 * device, const Vec3d & p) {
        return device->get_world_base_position() + worldRotation(device).rotate(p * (device->get_world_scale() * 0.001));
    }

    static Rigid frame(const Vec3d & origin, const Vec3d & x, const Vec3d & z) {
        const Vec3d X = x / x.norm(), Z = z / z.norm(), Y = cross(Z, X);
        Mat3x3d R(Mat3x3d::Line(X[0], Y[0], Z[0]), Mat3x3d::Line(X[1], Y[1], Z[1]), Mat3x3d::Line(X[2], Y[2], Z[2]));
        Quat q;
        q.fromMatrix(R);
        q.normalize();
        return Rigid(origin, q);
    }

    // frame of the body carrying a part, for the angles of the model (frame of the device, mm)
    static Rigid bodyFrame(const std::string & name, const std::vector<double> & theta) {
        const Inverse3Model::Pose p = Inverse3Model::pose(theta);
        const Vec3d z(0, 0, 1);
        const Vec3d S = p.point(0, 0, Inverse3Model::SHOULDER), E1 = p.point(p.E1[0], 0, p.E1[1]),
                    E2 = p.point(p.E2[0], 0, p.E2[1]), D = p.point(p.D[0], 0, p.D[1]);
        if (name == "colonne") return Rigid(Vec3d(0, 0, 0), Quat(0, 0, 0, 1));
        if (name == "bras_1_actionne" || name == "axe_coude_1") return frame(S, E1 - S, p.ew);
        if (name == "bras_2_actionne" || name == "axe_coude_2") return frame(S, E2 - S, p.ew);
        if (name == "bras_1_passif") return frame(E1, D - E1, p.ew);
        if (name == "bras_2_passif") return frame(E2, D - E2, p.ew);
        if (name == "attache" || name == "axe_final") return frame(D, p.eu, z);
        return frame(Vec3d(0, 0, 0), p.eu, z);   // bloc, axe_epaule and unknown parts: turn with the block
    }

    static Vec4f colour(const std::string & name) {
        if (name == "colonne") return Vec4f(0.6f, 0.6f, 0.6f, 1.0f);
        if (name == "bloc") return Vec4f(0.29f, 0.47f, 0.76f, 1.0f);
        if (name.rfind("axe", 0) == 0) return Vec4f(0.8f, 0.8f, 0.8f, 1.0f);
        if (name == "attache") return Vec4f(0.82f, 0.54f, 0.16f, 1.0f);
        if (name.find("actionne") != std::string::npos) return Vec4f(0.2f, 0.2f, 0.2f, 1.0f);
        return Vec4f(0.45f, 0.45f, 0.45f, 1.0f);
    }

    static void multiply(const Rigid & r) {
        core::Mat<4,4, GLdouble> M;
        r.getOrientation().writeOpenGlMatrix((double *) M.ptr());
        M[3][0] = r.getCenter()[0];
        M[3][1] = r.getCenter()[1];
        M[3][2] = r.getCenter()[2];
        glMultMatrixd((double *) M.ptr());
    }

    // OBJ: "o name", "v x y z", "vn x y z", "f a//na b//nb c//nc" (also "a", "a/t", "a/t/n"; polygons as fans).
    // Metres, Y up -> frame of the device: mm, z up. Then each part is put in the frame of its body.
    void load() {
        m_parts.clear();
        m_reference = Inverse3Model::thetas(-88.23, 147.92, 17.14);
        const std::string path = core::helper::FileRepository::getFullPath(d_filename.getValue());
        std::ifstream in(path);
        if (!in) {
            std::cerr << "[Inverse3Viewer] Cannot read the mesh '" << d_filename.getValue() << "'" << std::endl;
            return;
        }
        auto device = [](double x, double y, double z, double k) { return Vec3d(x * k, -z * k, y * k); };
        std::vector<Vec3d> v, vn;
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream ls(line);
            std::string key;
            ls >> key;
            if (key == "#") {
                std::string word;
                ls >> word;
                double a0, a1, a2;
                if (word == "reference_angles" && (ls >> a0 >> a1 >> a2)) m_reference = Inverse3Model::thetas(a0, a1, a2);
            } else if (key == "o" || key == "g") {
                std::string name;
                ls >> name;
                m_parts.push_back({name, {}, {}});
            } else if (key == "v" || key == "vn") {
                double x, y, z;
                ls >> x >> y >> z;
                if (key == "v") v.push_back(device(x, y, z, 1000.0));
                else vn.push_back(device(x, y, z, 1.0));
            } else if (key == "f") {
                if (m_parts.empty()) m_parts.push_back({"bloc", {}, {}});
                std::vector<std::pair<int, int>> corners;   // (vertex, normal), 0-based, -1 = none
                std::string token;
                while (ls >> token) {
                    int a = 0, n = 0;
                    const size_t s1 = token.find('/'), s2 = token.rfind('/');
                    a = std::stoi(token.substr(0, s1));
                    if (s1 != std::string::npos && s2 != s1 && s2 + 1 < token.size()) n = std::stoi(token.substr(s2 + 1));
                    corners.push_back({a > 0 ? a - 1 : int(v.size()) + a, n > 0 ? n - 1 : (n < 0 ? int(vn.size()) + n : -1)});
                }
                Part & part = m_parts.back();
                for (size_t k = 1; k + 1 < corners.size(); k++) {
                    const std::pair<int, int> tri[3] = {corners[0], corners[k], corners[k + 1]};
                    const Vec3d face = cross(v[tri[1].first] - v[tri[0].first], v[tri[2].first] - v[tri[0].first]);
                    for (const auto & c : tri) {
                        part.positions.push_back(v[c.first]);
                        part.normals.push_back(c.second >= 0 ? vn[c.second] : face / (face.norm() + 1e-12));
                    }
                }
            }
        }
        for (Part & part : m_parts) {
            const Rigid F = PoE::inverse(bodyFrame(part.name, m_reference));
            for (size_t i = 0; i < part.positions.size(); i++) {
                part.positions[i] = F.getCenter() + F.getOrientation().rotate(part.positions[i]);
                part.normals[i] = F.getOrientation().rotate(part.normals[i]);
            }
        }
    }
};

} // namespace assist::haply
