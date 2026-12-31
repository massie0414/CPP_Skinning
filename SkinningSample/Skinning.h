// スキニングの計算 (骨格、スキンウェイト、逆バインド行列、Linear Blend Skinning)
//
// 座標はXが右、Yが上、Zが手前に向かって増える右手系です。
// 行列は列ベクトルに左から掛けます (OpenGL・GLSLと同じ規約)。

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>
#include <vector>

namespace Skinning
{
    // ------------------------------------------------------------
    // ベクトルと行列
    // ------------------------------------------------------------
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    inline Vector3 operator+(const Vector3& a, const Vector3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    inline Vector3 operator-(const Vector3& a, const Vector3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    inline Vector3 operator*(const Vector3& v, float s) { return { v.x * s, v.y * s, v.z * s }; }

    inline float Length(const Vector3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

    inline Vector3 Cross(const Vector3& a, const Vector3& b)
    {
        return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
    }

    inline Vector3 Normalize(const Vector3& v)
    {
        const float length = Length(v);
        return length > 0.0f ? v * (1.0f / length) : v;
    }

    // m[列][行]。GLSLのmat4と同じ並びなので、そのままシェーダーへ渡せる。
    struct Matrix4
    {
        float m[4][4] = { { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };
    };

    inline Matrix4 operator*(const Matrix4& a, const Matrix4& b)
    {
        Matrix4 result;
        for (int column = 0; column < 4; ++column)
        {
            for (int row = 0; row < 4; ++row)
            {
                float sum = 0.0f;
                for (int i = 0; i < 4; ++i)
                {
                    sum += a.m[i][row] * b.m[column][i];
                }
                result.m[column][row] = sum;
            }
        }
        return result;
    }

    inline Vector3 TransformPoint(const Matrix4& a, const Vector3& v)
    {
        return {
            a.m[0][0] * v.x + a.m[1][0] * v.y + a.m[2][0] * v.z + a.m[3][0],
            a.m[0][1] * v.x + a.m[1][1] * v.y + a.m[2][1] * v.z + a.m[3][1],
            a.m[0][2] * v.x + a.m[1][2] * v.y + a.m[2][2] * v.z + a.m[3][2],
        };
    }

    inline Matrix4 Translation(const Vector3& v)
    {
        Matrix4 result;
        result.m[3][0] = v.x;
        result.m[3][1] = v.y;
        result.m[3][2] = v.z;
        return result;
    }

    inline Matrix4 RotationX(float radians)
    {
        const float c = std::cos(radians);
        const float s = std::sin(radians);
        Matrix4 result;
        result.m[1][1] = c;
        result.m[1][2] = s;
        result.m[2][1] = -s;
        result.m[2][2] = c;
        return result;
    }

    inline Matrix4 RotationZ(float radians)
    {
        const float c = std::cos(radians);
        const float s = std::sin(radians);
        Matrix4 result;
        result.m[0][0] = c;
        result.m[0][1] = s;
        result.m[1][0] = -s;
        result.m[1][1] = c;
        return result;
    }

    // 回転と平行移動だけの行列の逆行列 (拡大縮小を含む行列には使えない)
    inline Matrix4 InverseRigid(const Matrix4& a)
    {
        Matrix4 result;
        for (int column = 0; column < 3; ++column)
        {
            for (int row = 0; row < 3; ++row)
            {
                result.m[column][row] = a.m[row][column];
            }
        }
        const Vector3 translation = { a.m[3][0], a.m[3][1], a.m[3][2] };
        const Vector3 inverse = TransformPoint(result, translation) * -1.0f;
        result.m[3][0] = inverse.x;
        result.m[3][1] = inverse.y;
        result.m[3][2] = inverse.z;
        return result;
    }

    // ------------------------------------------------------------
    // 骨格
    // ------------------------------------------------------------
    enum Bone
    {
        Shoulder,
        UpperArm,
        ForeArm,
        Hand,
        BoneCount,
    };

    using BoneMatrices = std::array<Matrix4, BoneCount>;

    constexpr int kParents[BoneCount] = { -1, Shoulder, UpperArm, ForeArm };

    // Bind Poseでの関節の位置。腕はX軸に沿ってまっすぐ伸びている。
    constexpr float kJointX[BoneCount] = { 0.0f, 1.4f, 4.0f, 7.0f };
    constexpr float kHandTipX = 8.4f;

    // 親のボーンに対する回転 (度)
    struct BoneRotation
    {
        float bend = 0.0f;  // Z軸まわり: 曲げる
        float twist = 0.0f; // X軸まわり: ひねる
    };
    using Pose = std::array<BoneRotation, BoneCount>;

    // 親から順に行列を掛けて、各ボーンのグローバル行列を求める
    inline BoneMatrices CalculateGlobalMatrices(const Pose& pose)
    {
        constexpr float toRadians = std::numbers::pi_v<float> / 180.0f;

        BoneMatrices globals;
        for (int bone = 0; bone < BoneCount; ++bone)
        {
            const int parent = kParents[bone];
            const float offset = kJointX[bone] - (parent >= 0 ? kJointX[parent] : 0.0f);
            const Matrix4 local = Translation({ offset, 0.0f, 0.0f })
                * RotationZ(pose[bone].bend * toRadians)
                * RotationX(pose[bone].twist * toRadians);
            globals[bone] = parent >= 0 ? globals[parent] * local : local;
        }
        return globals;
    }

    // Bind Poseのグローバル行列の逆行列。姿勢が変わっても変化しないので、最初に1回だけ求めればよい。
    inline BoneMatrices CalculateInverseBindMatrices()
    {
        BoneMatrices result = CalculateGlobalMatrices(Pose{});
        for (Matrix4& matrix : result)
        {
            matrix = InverseRigid(matrix);
        }
        return result;
    }

    // SkinMatrix = CurrentBoneGlobalMatrix × InverseBindMatrix
    inline BoneMatrices CalculateSkinMatrices(const BoneMatrices& globals, const BoneMatrices& inverseBinds)
    {
        BoneMatrices result;
        for (int bone = 0; bone < BoneCount; ++bone)
        {
            result[bone] = globals[bone] * inverseBinds[bone];
        }
        return result;
    }

    // ------------------------------------------------------------
    // 頂点とスキンウェイト
    // ------------------------------------------------------------
    struct Vertex
    {
        Vector3 position; // Bind Poseでの位置 (モデル空間)
        Vector3 normal;
        int boneIndex[4] = {};
        float weight[4] = {}; // 合計が1.0になるようにする
    };

    // 関節をまたぐときに、ウェイトを変化させる範囲 (関節からの距離)
    constexpr float kBlendHalfWidth[BoneCount] = { 0.0f, 0.6f, 1.0f, 0.6f };

    // 腕に沿った位置xから、影響するボーンとウェイトを決める。
    // smoothがfalseなら、関節を境に1本のボーンだけへ割り当てる。
    inline void SetWeights(Vertex& vertex, bool smooth)
    {
        const float x = vertex.position.x;
        int bone = Shoulder;
        float t = 0.0f; // 次のボーンのウェイト
        for (int next = UpperArm; next < BoneCount; ++next)
        {
            const float start = kJointX[next] - kBlendHalfWidth[next];
            if (x >= start)
            {
                bone = next - 1;
                t = std::clamp((x - start) / (2.0f * kBlendHalfWidth[next]), 0.0f, 1.0f);
            }
        }
        if (!smooth)
        {
            t = t < 0.499f ? 0.0f : 1.0f;
        }

        vertex.boneIndex[0] = bone;
        vertex.boneIndex[1] = std::min(bone + 1, static_cast<int>(Hand));
        vertex.weight[0] = 1.0f - t;
        vertex.weight[1] = t;
    }

    // 指定したボーンから受ける影響の大きさ
    inline float WeightOf(const Vertex& vertex, int bone)
    {
        float result = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            if (vertex.boneIndex[i] == bone)
            {
                result += vertex.weight[i];
            }
        }
        return result;
    }

    // Linear Blend Skinning: v' = Σ (w_i × M_i × v)
    // 画面のメッシュは同じ計算を頂点シェーダーで行う。こちらは点や数値の表示に使う。
    inline Vector3 SkinPosition(const Vertex& vertex, const BoneMatrices& skinMatrices)
    {
        Vector3 result;
        for (int i = 0; i < 4; ++i)
        {
            result = result + TransformPoint(skinMatrices[vertex.boneIndex[i]], vertex.position) * vertex.weight[i];
        }
        return result;
    }

    // ------------------------------------------------------------
    // 腕のメッシュ (断面の輪をX軸に沿って並べた筒)
    // ------------------------------------------------------------
    constexpr int kSegments = 24;     // 1つの輪の頂点数
    constexpr int kRings = 46;        // 輪の数
    constexpr float kRingStart = -0.4f;
    constexpr float kRingStep = 0.2f;

    struct Mesh
    {
        std::vector<Vertex> vertices;
        std::vector<unsigned int> triangles;
        std::vector<unsigned int> lines;
    };

    // xの位置にある輪の、segment番目の頂点の番号。segmentは上 (Y+) から手前 (Z+) へ15度ずつ進む。
    inline int VertexIndex(float x, int segment)
    {
        const int ring = static_cast<int>(std::round((x - kRingStart) / kRingStep));
        return ring * kSegments + segment % kSegments;
    }

    inline Mesh CreateArmMesh(bool smoothWeights)
    {
        struct Section
        {
            float x;
            float radiusY;
            float radiusZ;
        };
        constexpr Section sections[] = {
            { -0.4f, 0.0f, 0.0f }, { -0.2f, 0.58f, 0.58f }, { 0.0f, 0.72f, 0.72f }, { 1.4f, 0.74f, 0.74f },
            { 2.6f, 0.68f, 0.68f }, { 3.6f, 0.58f, 0.58f }, { 4.4f, 0.58f, 0.58f }, { 5.2f, 0.60f, 0.60f },
            { 6.4f, 0.42f, 0.42f }, { 7.0f, 0.40f, 0.36f }, { 7.6f, 0.56f, 0.30f }, { 8.2f, 0.50f, 0.26f },
            { 8.4f, 0.38f, 0.22f }, { 8.6f, 0.0f, 0.0f },
        };

        Mesh mesh;
        size_t section = 0;
        for (int ring = 0; ring < kRings; ++ring)
        {
            const float x = kRingStart + kRingStep * ring;
            while (section + 2 < std::size(sections) && x > sections[section + 1].x + 0.001f)
            {
                ++section;
            }
            const Section& a = sections[section];
            const Section& b = sections[section + 1];
            const float t = std::clamp((x - a.x) / (b.x - a.x), 0.0f, 1.0f);

            for (int segment = 0; segment < kSegments; ++segment)
            {
                const float angle = 2.0f * std::numbers::pi_v<float> * segment / kSegments;
                Vertex vertex;
                vertex.position = { x, std::cos(angle) * std::lerp(a.radiusY, b.radiusY, t), std::sin(angle) * std::lerp(a.radiusZ, b.radiusZ, t) };
                SetWeights(vertex, smoothWeights);
                mesh.vertices.push_back(vertex);
            }
        }

        const auto addTriangle = [&mesh](unsigned int i0, unsigned int i1, unsigned int i2)
        {
            mesh.triangles.insert(mesh.triangles.end(), { i0, i1, i2 });
            const Vector3 p0 = mesh.vertices[i0].position;
            const Vector3 normal = Cross(mesh.vertices[i1].position - p0, mesh.vertices[i2].position - p0);
            for (const unsigned int index : { i0, i1, i2 })
            {
                mesh.vertices[index].normal = mesh.vertices[index].normal + normal;
            }
        };
        for (int ring = 0; ring < kRings; ++ring)
        {
            for (int segment = 0; segment < kSegments; ++segment)
            {
                const unsigned int current = ring * kSegments + segment;
                const unsigned int side = ring * kSegments + (segment + 1) % kSegments;
                mesh.lines.insert(mesh.lines.end(), { current, side });
                if (ring + 1 < kRings)
                {
                    addTriangle(current, side, current + kSegments);
                    addTriangle(side, side + kSegments, current + kSegments);
                    mesh.lines.insert(mesh.lines.end(), { current, current + kSegments });
                }
            }
        }
        for (Vertex& vertex : mesh.vertices)
        {
            vertex.normal = Normalize(vertex.normal);
        }
        return mesh;
    }
}
