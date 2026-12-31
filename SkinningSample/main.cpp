// スキニングのサンプル (Win32 + OpenGL + GDI+)
//
// 次の4つを確認できます。
//   1: ボーンとメッシュ  2: スキンウェイト  3: Linear Blend Skinning  4: 逆バインド行列
// スキニングの計算は Skinning.h、頂点シェーダーは GLRenderer.h にあります。
//
// 3D表示はOpenGL、文字・グラフ・ボーンの表示はGDI+で描き、最後に重ねています。

#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <objidl.h>
#include <dwmapi.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <format>
#include <iterator>
#include <numbers>
#include <string>
#include <vector>

// NOMINMAXを定義するとGDI+のヘッダーがmin/maxを見つけられないため補う
namespace Gdiplus
{
    using std::max;
    using std::min;
}
#include <gdiplus.h>

#include "GLRenderer.h"
#include "Skinning.h"

#pragma comment(lib, "gdiplus.lib")
#pragma comment(lib, "dwmapi.lib")

using namespace Gdiplus;
using Skinning::BoneMatrices;
using Skinning::Matrix4;
using Skinning::Pose;
using Skinning::Vector3;
using Skinning::Vertex;

namespace
{
    // 画面はこの大きさを基準に設計し、ウィンドウサイズに合わせて拡大縮小する
    constexpr float kCanvasWidth = 1280.0f;
    constexpr float kCanvasHeight = 720.0f;

    const RectF kField(40.0f, 104.0f, 640.0f, 548.0f);       // 左側の3D表示
    const RectF kUpperPanel(700.0f, 104.0f, 540.0f, 282.0f); // 右上の数値
    const RectF kLowerPanel(700.0f, 398.0f, 540.0f, 254.0f); // 右下の図

    constexpr float kToRadians = std::numbers::pi_v<float> / 180.0f;

    // ------------------------------------------------------------
    // モード
    // ------------------------------------------------------------
    enum class Mode
    {
        Follow,      // ボーンとメッシュ
        Weights,     // スキンウェイト
        Blend,       // Linear Blend Skinning
        InverseBind, // 逆バインド行列
    };

    // どのモードも、進み具合 (0～1) と条件だけで画面が決まる
    struct ModeInfo
    {
        const wchar_t* title;
        float duration;       // 1周にかかる秒数
        Vector3 cameraTarget;
        float cameraDistance;
    };
    constexpr ModeInfo kModeInfos[] = {
        { L"1. ボーンとメッシュ", 8.0f, { 3.7f, 2.1f, 0.0f }, 16.5f },
        { L"2. スキンウェイト", 7.0f, { 4.2f, 0.9f, 0.0f }, 10.0f },
        { L"3. Linear Blend Skinning", 8.0f, { 4.0f, 0.4f, 0.0f }, 7.2f },
        { L"4. Bind Poseと逆バインド行列", 8.0f, { 7.0f, 3.0f, 0.0f }, 21.5f },
    };

    // モード2～4の肘の角度は、直線的に増やす→止める→減らす→止める、の順に変える
    constexpr float kMoveRatio = 0.4f;
    constexpr float kHoldRatio = 0.1f;
    constexpr float kStepDegrees = 10.0f; // ← → キーで動かす角度

    // カメラ
    constexpr float kStartYaw = -18.0f;
    constexpr float kStartPitch = 16.0f;
    constexpr float kFieldOfView = 36.0f; // 縦の視野角 (度)

    // 状態
    Mode g_mode = Mode::Follow;
    float g_progress = 0.0f; // 0～1
    bool g_paused = false;
    bool g_isSkinned = true;        // モード1: メッシュをスキニングするか
    bool g_isSmooth = true;         // モード2: ウェイトをなめらかに変化させるか
    bool g_isTwist = false;         // モード3: 曲げる代わりにひねるか
    bool g_usesInverseBind = true;  // モード4: 逆バインド行列を使うか
    float g_yaw = kStartYaw;        // カメラ (度)
    float g_pitch = kStartPitch;    // カメラ (度)
    bool g_dragging = false;
    POINT g_dragPosition = {};

    // 0: なめらかなウェイト  1: 関節を境に切り替わるウェイト
    std::vector<Skinning::Mesh> g_meshes;
    BoneMatrices g_inverseBinds;
    GLRenderer::Renderer g_renderer;

    const Color kBackgroundColor(255, 24, 27, 36);
    const Color kTextColor(255, 235, 238, 245);
    const Color kSubTextColor(255, 160, 168, 185);
    const Color kPanelColor(255, 36, 41, 54);
    const Color kLineColor(255, 74, 82, 102);
    const Color kRedColor(255, 255, 122, 105);
    const Color kResultColor(255, 255, 214, 92);

    const Color kBoneColors[] = {
        Color(255, 120, 220, 130), // Shoulder
        Color(255, 84, 170, 255),  // UpperArm
        Color(255, 255, 146, 72),  // ForeArm
        Color(255, 214, 150, 255), // Hand
    };
    constexpr const wchar_t* kBoneNames[] = { L"Shoulder", L"UpperArm", L"ForeArm", L"Hand" };

    Color WithAlpha(const Color& color, BYTE alpha)
    {
        return Color(alpha, color.GetR(), color.GetG(), color.GetB());
    }

    // ------------------------------------------------------------
    // 更新
    // ------------------------------------------------------------
    const ModeInfo& CurrentModeInfo()
    {
        return kModeInfos[static_cast<int>(g_mode)];
    }

    float MaxElbowDegrees()
    {
        switch (g_mode)
        {
        case Mode::Weights: return 100.0f;
        case Mode::Blend:   return g_isTwist ? 180.0f : 120.0f;
        default:            return 40.0f;
        }
    }

    // モード2～4の肘の角度
    float ElbowDegrees()
    {
        const float maxDegrees = MaxElbowDegrees();
        const float p = g_progress;
        if (p < kMoveRatio)
        {
            return maxDegrees * p / kMoveRatio;
        }
        if (p < kMoveRatio + kHoldRatio)
        {
            return maxDegrees;
        }
        return maxDegrees * std::max(1.0f - (p - kMoveRatio - kHoldRatio) / kMoveRatio, 0.0f);
    }

    // アニメーション: 時間に応じて、親のボーンに対する回転を決める
    Pose CurrentPose()
    {
        Pose pose;
        switch (g_mode)
        {
        case Mode::Follow:
        {
            // 始めと終わりがBind Poseになるように、腕を上げて手を振る
            const float angle = 2.0f * std::numbers::pi_v<float> * g_progress;
            const float raise = (1.0f - std::cos(angle)) / 2.0f;
            pose[Skinning::Shoulder].bend = 8.0f * raise;
            pose[Skinning::UpperArm].bend = 22.0f * raise;
            pose[Skinning::ForeArm].bend = 65.0f * raise;
            pose[Skinning::Hand].bend = 40.0f * raise * std::sin(angle * 4.0f);
            break;
        }
        case Mode::Blend:
            (g_isTwist ? pose[Skinning::ForeArm].twist : pose[Skinning::ForeArm].bend) = ElbowDegrees();
            break;
        default:
            pose[Skinning::ForeArm].bend = ElbowDegrees();
            break;
        }
        return pose;
    }

    void Update(float deltaTime)
    {
        if (!g_paused)
        {
            g_progress = std::fmod(g_progress + deltaTime / CurrentModeInfo().duration, 1.0f);
        }
    }

    void ChangeMode(Mode mode)
    {
        g_mode = mode;
        g_progress = 0.0f;
        g_paused = false;
    }

    // キーで動かしたときは、その状態を確認できるように止めておく。
    // きりのよい角度で止まるように、stepの倍数にそろえる。
    void StepProgress(int direction)
    {
        const float step = g_mode == Mode::Follow ? 0.025f : kMoveRatio * kStepDegrees / MaxElbowDegrees();
        g_progress = std::clamp((std::round(g_progress / step) + direction) * step, 0.0f, 1.0f);
        g_paused = true;
    }

    // Cキー: モードごとの条件を切り替える
    void ToggleOption()
    {
        switch (g_mode)
        {
        case Mode::Follow:      g_isSkinned = !g_isSkinned; break;
        case Mode::Weights:     g_isSmooth = !g_isSmooth; break;
        case Mode::Blend:       g_isTwist = !g_isTwist; break;
        case Mode::InverseBind: g_usesInverseBind = !g_usesInverseBind; break;
        }
    }

    void Reset()
    {
        ChangeMode(g_mode);
        g_isSkinned = true;
        g_isSmooth = true;
        g_isTwist = false;
        g_usesInverseBind = true;
        g_yaw = kStartYaw;
        g_pitch = kStartPitch;
    }

    void RotateView(float yaw, float pitch)
    {
        g_yaw = std::remainder(g_yaw + yaw, 360.0f);
        g_pitch = std::clamp(g_pitch + pitch, -10.0f, 85.0f);
    }

    // ------------------------------------------------------------
    // 1フレーム分の計算結果
    // ------------------------------------------------------------
    struct Frame
    {
        Pose pose;
        BoneMatrices globals;      // ボーンの現在のグローバル行列
        BoneMatrices skinMatrices; // 頂点シェーダーへ渡す行列
        const Skinning::Mesh* mesh = nullptr;
        int meshIndex = 0;
        Matrix4 view;
        Matrix4 projection;
    };

    Matrix4 RotationY(float radians)
    {
        const float c = std::cos(radians);
        const float s = std::sin(radians);
        Matrix4 result;
        result.m[0][0] = c;
        result.m[0][2] = -s;
        result.m[2][0] = s;
        result.m[2][2] = c;
        return result;
    }

    Matrix4 Perspective(float fieldOfView, float aspect, float nearZ, float farZ)
    {
        const float f = 1.0f / std::tan(fieldOfView / 2.0f);
        Matrix4 result;
        result.m[0][0] = f / aspect;
        result.m[1][1] = f;
        result.m[2][2] = (farZ + nearZ) / (nearZ - farZ);
        result.m[2][3] = -1.0f;
        result.m[3][2] = 2.0f * farZ * nearZ / (nearZ - farZ);
        result.m[3][3] = 0.0f;
        return result;
    }

    Frame CalculateFrame()
    {
        Frame frame;
        frame.pose = CurrentPose();
        frame.globals = Skinning::CalculateGlobalMatrices(frame.pose);
        frame.skinMatrices = Skinning::CalculateSkinMatrices(frame.globals, g_inverseBinds);
        if (g_mode == Mode::Follow && !g_isSkinned)
        {
            frame.skinMatrices = BoneMatrices{}; // 単位行列なので、頂点はBind Poseのまま動かない
        }
        if (g_mode == Mode::InverseBind && !g_usesInverseBind)
        {
            frame.skinMatrices = frame.globals; // 間違った計算の例
        }

        frame.meshIndex = g_mode == Mode::Weights && !g_isSmooth ? 1 : 0;
        frame.mesh = &g_meshes[frame.meshIndex];

        const ModeInfo& info = CurrentModeInfo();
        frame.view = Skinning::Translation({ 0.0f, 0.0f, -info.cameraDistance })
            * Skinning::RotationX(g_pitch * kToRadians)
            * RotationY(g_yaw * kToRadians)
            * Skinning::Translation(info.cameraTarget * -1.0f);
        frame.projection = Perspective(kFieldOfView * kToRadians, kField.Width / kField.Height, 0.5f, 100.0f);
        return frame;
    }

    // 3Dの位置を画面の位置に変換する
    PointF Project(const Frame& frame, const Vector3& position)
    {
        const Vector3 v = Skinning::TransformPoint(frame.view, position);
        const float depth = std::max(-v.z, 0.1f);
        return PointF(
            kField.X + kField.Width * (0.5f + 0.5f * frame.projection.m[0][0] * v.x / depth),
            kField.Y + kField.Height * (0.5f - 0.5f * frame.projection.m[1][1] * v.y / depth));
    }

    // ------------------------------------------------------------
    // 描画の部品
    // ------------------------------------------------------------
    enum class Align
    {
        Left,
        Center,
        Right,
    };

    constexpr const wchar_t* kFontName = L"Yu Gothic UI";

    void DrawString(Graphics& g, const std::wstring& text, float x, float y, float size, const Color& color,
        Align align = Align::Left, bool bold = false, const wchar_t* fontName = kFontName)
    {
        const Font font(fontName, size, bold ? FontStyleBold : FontStyleRegular, UnitPixel);
        const SolidBrush brush(color);
        StringFormat format(StringFormat::GenericTypographic());
        format.SetAlignment(align == Align::Left ? StringAlignmentNear : align == Align::Center ? StringAlignmentCenter : StringAlignmentFar);
        g.DrawString(text.c_str(), -1, &font, PointF(x, y), &format, &brush);
    }

    // 3D表示の上でも読めるように、縁取りを付けた文字
    void DrawLabel(Graphics& g, const std::wstring& text, const PointF& position, const Color& color, Align align = Align::Left)
    {
        const FontFamily family(kFontName);
        StringFormat format(StringFormat::GenericTypographic());
        format.SetAlignment(align == Align::Left ? StringAlignmentNear : align == Align::Center ? StringAlignmentCenter : StringAlignmentFar);
        GraphicsPath path;
        path.AddString(text.c_str(), -1, &family, FontStyleBold, 17.0f, position, &format);
        Pen outline(kBackgroundColor, 5.0f);
        outline.SetLineJoin(LineJoinRound);
        g.DrawPath(&outline, &path);
        const SolidBrush brush(color);
        g.FillPath(&brush, &path);
    }

    void DrawDot(Graphics& g, const PointF& center, float radius, const Color& color)
    {
        const SolidBrush brush(color);
        const Pen pen(kBackgroundColor, 2.0f);
        const RectF rect(center.X - radius, center.Y - radius, radius * 2.0f, radius * 2.0f);
        g.FillEllipse(&brush, rect);
        g.DrawEllipse(&pen, rect);
    }

    void DrawLine(Graphics& g, const PointF& a, const PointF& b, const Color& color, float width, bool dashed = false)
    {
        Pen pen(color, width);
        if (dashed)
        {
            pen.SetDashStyle(DashStyleDash);
        }
        g.DrawLine(&pen, a, b);
    }

    void FillRect(Graphics& g, const RectF& rect, const Color& color)
    {
        const SolidBrush brush(color);
        g.FillRectangle(&brush, rect);
    }

    // 「-0.00」と表示されないようにする
    float AvoidNegativeZero(float value)
    {
        return std::abs(value) < 0.005f ? 0.0f : value;
    }

    std::wstring FormatVector(const Vector3& v)
    {
        return std::format(L"({:.2f}, {:.2f}, {:.2f})", AvoidNegativeZero(v.x), AvoidNegativeZero(v.y), AvoidNegativeZero(v.z));
    }

    void DrawValueRow(Graphics& g, float y, const std::wstring& name, const std::wstring& value, const Color& color)
    {
        DrawString(g, name, kUpperPanel.X + 20.0f, y, 17.0f, kSubTextColor);
        DrawString(g, value, kUpperPanel.GetRight() - 20.0f, y, 17.0f, color, Align::Right, true);
    }

    // グラフの枠と目盛り。値から画面の位置への変換にも使う。
    struct Graph
    {
        RectF area;
        float minX;
        float maxX;
        float maxY;

        PointF ToCanvas(float x, float y) const
        {
            return PointF(area.X + area.Width * (x - minX) / (maxX - minX), area.GetBottom() - area.Height * y / maxY);
        }
    };

    void DrawGraphGrid(Graphics& g, const Graph& graph, const std::vector<float>& xs, const std::vector<float>& ys,
        const std::wstring& xUnit, const std::wstring& yUnit)
    {
        for (const float x : xs)
        {
            DrawLine(g, graph.ToCanvas(x, 0.0f), graph.ToCanvas(x, graph.maxY), kLineColor, 1.0f);
            DrawString(g, std::format(L"{:g}", x) + xUnit, graph.ToCanvas(x, 0.0f).X, graph.area.GetBottom() + 5.0f, 14.0f, kSubTextColor, Align::Center);
        }
        for (const float y : ys)
        {
            const PointF left = graph.ToCanvas(graph.minX, y);
            DrawLine(g, left, graph.ToCanvas(graph.maxX, y), kLineColor, 1.0f);
            DrawString(g, std::format(L"{:g}", y) + yUnit, left.X - 8.0f, left.Y - 10.0f, 14.0f, kSubTextColor, Align::Right);
        }
    }

    // ------------------------------------------------------------
    // 3D表示に重ねるもの
    // ------------------------------------------------------------
    // 親の関節の近くが太い、ひし形のボーン
    void DrawBones(Graphics& g, const Frame& frame)
    {
        for (int bone = 0; bone < Skinning::BoneCount; ++bone)
        {
            const float endX = bone + 1 < Skinning::BoneCount ? Skinning::kJointX[bone + 1] : Skinning::kHandTipX;
            const float length = endX - Skinning::kJointX[bone];
            const PointF start = Project(frame, Skinning::TransformPoint(frame.globals[bone], {}));
            const PointF end = Project(frame, Skinning::TransformPoint(frame.globals[bone], { length, 0.0f, 0.0f }));

            const PointF direction = end - start;
            const float screenLength = std::max(std::hypot(direction.X, direction.Y), 1.0f);
            const float halfWidth = std::min(screenLength * 0.12f, 9.0f);
            const PointF side(-direction.Y / screenLength * halfWidth, direction.X / screenLength * halfWidth);
            const PointF middle(start.X + direction.X * 0.18f, start.Y + direction.Y * 0.18f);
            const PointF points[] = { start, middle + side, end, middle - side };

            const SolidBrush brush(Color(215, 240, 243, 250));
            const Pen pen(kBackgroundColor, 1.5f);
            g.FillPolygon(&brush, points, 4);
            g.DrawPolygon(&pen, points, 4);
            DrawDot(g, start, 7.0f, kBoneColors[bone]);
        }
    }

    // モード2の頂点A～E。肘 (x = 4) の前後に0.4間隔で並んでいる。
    constexpr float kSampleX[] = { 3.2f, 3.6f, 4.0f, 4.4f, 4.8f };
    constexpr const wchar_t* kSampleNames[] = { L"A", L"B", L"C", L"D", L"E" };
    constexpr int kFrontSegment = 6; // 手前 (Z+) を向いた頂点

    const Vertex& SampleVertex(const Frame& frame, size_t index)
    {
        return frame.mesh->vertices[Skinning::VertexIndex(kSampleX[index], kFrontSegment)];
    }

    // モード3で計算を追う頂点。記事の例と同じく、ウェイトはUpperArm 0.7 / ForeArm 0.3。
    const Vertex& BlendVertex(const Frame& frame)
    {
        return frame.mesh->vertices[Skinning::VertexIndex(3.6f, 9)];
    }

    // モード4で計算を追う頂点。ForeArmだけの影響を受ける。
    const Vertex& InverseBindVertex(const Frame& frame)
    {
        return frame.mesh->vertices[Skinning::VertexIndex(5.6f, 0)];
    }

    // モード3: 肘の断面 (x = 4、ウェイトは0.5ずつ) の、いちばん細いところの太さ。Bind Poseを1とする。
    float ElbowThickness(const Frame& frame)
    {
        const Vector3 center = Skinning::TransformPoint(frame.globals[Skinning::ForeArm], {});
        float result = 1.0f;
        for (int segment = 0; segment < Skinning::kSegments; ++segment)
        {
            const Vertex& vertex = frame.mesh->vertices[Skinning::VertexIndex(Skinning::kJointX[Skinning::ForeArm], segment)];
            const Vector3 bindCenter = { Skinning::kJointX[Skinning::ForeArm], 0.0f, 0.0f };
            const float bindRadius = Skinning::Length(vertex.position - bindCenter);
            const float radius = Skinning::Length(Skinning::SkinPosition(vertex, frame.skinMatrices) - center);
            result = std::min(result, radius / bindRadius);
        }
        return result;
    }

    void DrawBlendMarkers(Graphics& g, const Frame& frame)
    {
        // 肘の断面
        std::vector<PointF> ring;
        for (int segment = 0; segment < Skinning::kSegments; ++segment)
        {
            const Vertex& vertex = frame.mesh->vertices[Skinning::VertexIndex(Skinning::kJointX[Skinning::ForeArm], segment)];
            ring.push_back(Project(frame, Skinning::SkinPosition(vertex, frame.skinMatrices)));
        }
        const Pen ringPen(kRedColor, 3.0f);
        g.DrawPolygon(&ringPen, ring.data(), static_cast<INT>(ring.size()));

        // 各ボーンで変換した位置と、それをウェイトで混ぜた位置
        const Vertex& vertex = BlendVertex(frame);
        const PointF upper = Project(frame, Skinning::TransformPoint(frame.skinMatrices[Skinning::UpperArm], vertex.position));
        const PointF fore = Project(frame, Skinning::TransformPoint(frame.skinMatrices[Skinning::ForeArm], vertex.position));
        const PointF result = Project(frame, Skinning::SkinPosition(vertex, frame.skinMatrices));
        DrawLine(g, upper, fore, kTextColor, 2.0f, true);
        DrawDot(g, upper, 8.0f, kBoneColors[Skinning::UpperArm]);
        DrawDot(g, fore, 8.0f, kBoneColors[Skinning::ForeArm]);
        DrawDot(g, result, 9.0f, kResultColor);

        // Bind Poseでは3つの点が重なるので、離れてから名前を付ける
        if (std::hypot(upper.X - fore.X, upper.Y - fore.Y) > 45.0f)
        {
            DrawLabel(g, L"M0 × v", PointF(upper.X - 14.0f, upper.Y - 12.0f), kBoneColors[Skinning::UpperArm], Align::Right);
            DrawLabel(g, L"M1 × v", PointF(fore.X + 14.0f, fore.Y - 12.0f), kBoneColors[Skinning::ForeArm]);
        }
        DrawLabel(g, L"v'", g_isTwist ? PointF(result.X + 16.0f, result.Y - 8.0f) : PointF(result.X, result.Y + 11.0f), kResultColor, Align::Center);
    }

    void DrawInverseBindMarkers(Graphics& g, const Frame& frame)
    {
        const Vertex& vertex = InverseBindVertex(frame);
        const PointF elbow = Project(frame, Skinning::TransformPoint(frame.globals[Skinning::ForeArm], {}));
        const PointF result = Project(frame, Skinning::SkinPosition(vertex, frame.skinMatrices));
        const PointF correct = Project(frame, Skinning::TransformPoint(frame.globals[Skinning::ForeArm] * g_inverseBinds[Skinning::ForeArm], vertex.position));
        DrawLine(g, elbow, result, kResultColor, 2.0f, true);
        if (!g_usesInverseBind)
        {
            DrawDot(g, correct, 7.0f, kTextColor);
            DrawLabel(g, L"本来の位置", PointF(correct.X - 12.0f, correct.Y - 30.0f), kTextColor, Align::Right);
        }
        DrawDot(g, result, 9.0f, kResultColor);
        DrawLabel(g, L"v'", PointF(result.X + 12.0f, result.Y - 26.0f), kResultColor);
    }

    void DrawField(Graphics& g, const Frame& frame)
    {
        g.SetClip(kField);
        DrawBones(g, frame);

        switch (g_mode)
        {
        case Mode::Follow:
            for (int bone = 0; bone < Skinning::BoneCount; ++bone)
            {
                const PointF joint = Project(frame, Skinning::TransformPoint(frame.globals[bone], {}));
                const float offsetY = bone == Skinning::Shoulder ? -62.0f : 32.0f; // 隣のUpperArmと重ならないように上へ
                DrawLabel(g, kBoneNames[bone], PointF(joint.X + 6.0f, joint.Y + offsetY), kBoneColors[bone], Align::Center);
            }
            break;
        case Mode::Weights:
            for (size_t i = 0; i < std::size(kSampleX); ++i)
            {
                const PointF position = Project(frame, Skinning::SkinPosition(SampleVertex(frame, i), frame.skinMatrices));
                DrawDot(g, position, 6.0f, kTextColor);
                DrawLabel(g, kSampleNames[i], PointF(position.X, position.Y + 8.0f), kTextColor, Align::Center);
            }
            break;
        case Mode::Blend:
            DrawBlendMarkers(g, frame);
            break;
        case Mode::InverseBind:
            DrawInverseBindMarkers(g, frame);
            break;
        }

        // 色の凡例。腕と重なっても読めるように、下に帯を敷く。
        FillRect(g, RectF(kField.X, kField.Y, kField.Width, 44.0f), WithAlpha(kPanelColor, 225));
        float x = kField.X + 16.0f;
        for (int bone = 0; bone < Skinning::BoneCount; ++bone)
        {
            DrawDot(g, PointF(x + 7.0f, kField.Y + 23.0f), 7.0f, kBoneColors[bone]);
            DrawString(g, kBoneNames[bone], x + 20.0f, kField.Y + 11.0f, 16.0f, kBoneColors[bone]);
            x += 112.0f;
        }
        g.ResetClip();
    }

    // ------------------------------------------------------------
    // 右側のパネル
    // ------------------------------------------------------------
    void DrawFollowPanels(Graphics& g, const Frame& frame)
    {
        const float left = kUpperPanel.X + 20.0f;
        DrawString(g, L"ボーンの階層構造と回転", left, kUpperPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        DrawString(g, L"親に対する角度", kUpperPanel.X + 385.0f, kUpperPanel.Y + 50.0f, 15.0f, kSubTextColor, Align::Right);
        DrawString(g, L"全体での角度", kUpperPanel.GetRight() - 20.0f, kUpperPanel.Y + 50.0f, 15.0f, kSubTextColor, Align::Right);

        float globalDegrees = 0.0f;
        for (int bone = 0; bone < Skinning::BoneCount; ++bone)
        {
            const float y = kUpperPanel.Y + 82.0f + 46.0f * bone;
            const float x = left + 30.0f * bone;
            globalDegrees += frame.pose[bone].bend;
            if (bone > 0)
            {
                DrawLine(g, PointF(x - 18.0f, y - 14.0f), PointF(x - 18.0f, y + 14.0f), kSubTextColor, 1.5f);
                DrawLine(g, PointF(x - 18.0f, y + 14.0f), PointF(x - 4.0f, y + 14.0f), kSubTextColor, 1.5f);
            }
            DrawString(g, kBoneNames[bone], x, y, 20.0f, kBoneColors[bone], Align::Left, true);
            DrawString(g, std::format(L"{:.0f}°", AvoidNegativeZero(std::round(frame.pose[bone].bend))), kUpperPanel.X + 385.0f, y, 20.0f, kTextColor, Align::Right, true);
            DrawString(g, std::format(L"{:.0f}°", AvoidNegativeZero(std::round(globalDegrees))), kUpperPanel.GetRight() - 20.0f, y, 20.0f, kTextColor, Align::Right, true);
        }

        // 処理の流れ
        DrawString(g, L"処理の流れ", kLowerPanel.X + 20.0f, kLowerPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        struct Step
        {
            const wchar_t* name;
            const wchar_t* detail;
        };
        constexpr Step steps[] = {
            { L"アニメーション", L"ボーンの角度を決める" },
            { L"ボーン行列", L"親から順に行列を掛ける" },
            { L"スキニング", L"頂点シェーダーで頂点を動かす" },
            { L"描画", L"変形したメッシュを表示する" },
        };
        for (int i = 0; i < 4; ++i)
        {
            const bool isSkipped = i == 2 && !g_isSkinned;
            const RectF box(kLowerPanel.X + 20.0f, kLowerPanel.Y + 48.0f + 50.0f * i, 160.0f, 34.0f);
            const Color color = isSkipped ? kRedColor : i == 2 ? kResultColor : kSubTextColor;
            FillRect(g, box, WithAlpha(color, 40));
            const Pen pen(color, 1.5f);
            g.DrawRectangle(&pen, box);
            DrawString(g, steps[i].name, box.X + box.Width / 2.0f, box.Y + 5.0f, 17.0f, isSkipped ? kRedColor : kTextColor, Align::Center, true);
            DrawString(g, isSkipped ? L"なし（頂点はBind Poseのまま）" : steps[i].detail, box.GetRight() + 18.0f, box.Y + 5.0f, 17.0f,
                isSkipped ? kRedColor : kSubTextColor);
            if (i < 3)
            {
                const float x = box.X + box.Width / 2.0f;
                Pen arrow(kSubTextColor, 2.0f);
                arrow.SetEndCap(LineCapArrowAnchor);
                g.DrawLine(&arrow, PointF(x, box.GetBottom() + 1.0f), PointF(x, box.GetBottom() + 15.0f));
            }
        }
    }

    void DrawWeightPanels(Graphics& g, const Frame& frame)
    {
        const float left = kUpperPanel.X + 20.0f;
        DrawString(g, L"頂点のウェイト（合計は1.0）", left, kUpperPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        for (size_t i = 0; i < std::size(kSampleX); ++i)
        {
            const Vertex& vertex = SampleVertex(frame, i);
            const float upper = Skinning::WeightOf(vertex, Skinning::UpperArm);
            const float fore = Skinning::WeightOf(vertex, Skinning::ForeArm);
            const float y = kUpperPanel.Y + 56.0f + 43.0f * i;
            DrawString(g, kSampleNames[i], left, y, 20.0f, kTextColor, Align::Left, true);
            DrawString(g, std::format(L"{:.1f}", upper), left + 74.0f, y, 20.0f, kBoneColors[Skinning::UpperArm], Align::Right, true);
            const float barLeft = left + 90.0f;
            constexpr float barWidth = 350.0f;
            FillRect(g, RectF(barLeft, y + 3.0f, barWidth * upper, 24.0f), kBoneColors[Skinning::UpperArm]);
            FillRect(g, RectF(barLeft + barWidth * upper, y + 3.0f, barWidth * fore, 24.0f), kBoneColors[Skinning::ForeArm]);
            DrawString(g, std::format(L"{:.1f}", fore), kUpperPanel.GetRight() - 20.0f, y, 20.0f, kBoneColors[Skinning::ForeArm], Align::Right, true);
        }

        DrawString(g, L"腕に沿った位置とウェイト", kLowerPanel.X + 20.0f, kLowerPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        const Graph graph = { RectF(kLowerPanel.X + 60.0f, kLowerPanel.Y + 56.0f, 450.0f, 160.0f), 0.0f, 8.0f, 1.0f };
        DrawGraphGrid(g, graph, { 0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f }, { 0.0f, 0.5f, 1.0f }, L"", L"");
        for (int bone = 0; bone < Skinning::BoneCount; ++bone)
        {
            std::vector<PointF> points;
            for (int i = 0; i <= 800; ++i)
            {
                Vertex vertex;
                vertex.position.x = i * 0.01f;
                Skinning::SetWeights(vertex, g_isSmooth);
                points.push_back(graph.ToCanvas(vertex.position.x, Skinning::WeightOf(vertex, bone)));
            }
            const Pen pen(kBoneColors[bone], 3.0f);
            g.DrawLines(&pen, points.data(), static_cast<INT>(points.size()));
        }
        for (size_t i = 0; i < std::size(kSampleX); ++i)
        {
            const PointF position = graph.ToCanvas(kSampleX[i], Skinning::WeightOf(SampleVertex(frame, i), Skinning::ForeArm));
            DrawDot(g, position, 5.0f, kTextColor);
            DrawString(g, kSampleNames[i], graph.ToCanvas(kSampleX[i], 1.0f).X, graph.area.Y - 22.0f, 14.0f, kTextColor, Align::Center, true);
        }
    }

    void DrawBlendPanels(Graphics& g, const Frame& frame)
    {
        const Vertex& vertex = BlendVertex(frame);
        const float degrees = ElbowDegrees();
        const float thickness = ElbowThickness(frame);
        const float top = kUpperPanel.Y;
        DrawString(g, L"v' = 0.7 × M0 × v + 0.3 × M1 × v", kUpperPanel.X + 20.0f, top + 12.0f, 20.0f, kTextColor, Align::Left, true);
        DrawValueRow(g, top + 54.0f, g_isTwist ? L"ひねる角度" : L"曲げる角度", std::format(L"{:.0f}°", degrees), kTextColor);
        DrawValueRow(g, top + 90.0f, L"元の頂点 v", FormatVector(vertex.position), kTextColor);
        DrawValueRow(g, top + 126.0f, L"M0 × v（UpperArmで変換）",
            FormatVector(Skinning::TransformPoint(frame.skinMatrices[Skinning::UpperArm], vertex.position)), kBoneColors[Skinning::UpperArm]);
        DrawValueRow(g, top + 162.0f, L"M1 × v（ForeArmで変換）",
            FormatVector(Skinning::TransformPoint(frame.skinMatrices[Skinning::ForeArm], vertex.position)), kBoneColors[Skinning::ForeArm]);
        DrawValueRow(g, top + 198.0f, L"v'（ウェイトで混ぜた結果）", FormatVector(Skinning::SkinPosition(vertex, frame.skinMatrices)), kResultColor);
        DrawValueRow(g, top + 234.0f, L"肘の断面の太さ（赤い輪）", std::format(L"{:.0f}%", thickness * 100.0f), kRedColor);

        DrawString(g, L"角度と、肘の断面のいちばん細いところの太さ", kLowerPanel.X + 20.0f, kLowerPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        const Graph graph = { RectF(kLowerPanel.X + 70.0f, kLowerPanel.Y + 56.0f, 440.0f, 160.0f), 0.0f, 180.0f, 100.0f };
        DrawGraphGrid(g, graph, { 0.0f, 45.0f, 90.0f, 135.0f, 180.0f }, { 0.0f, 50.0f, 100.0f }, L"°", L"%");
        std::vector<PointF> points;
        for (int i = 0; i <= 180; ++i)
        {
            // 同じ長さで角度がθ違う2つのベクトルの平均は、長さがcos(θ/2)倍になる
            points.push_back(graph.ToCanvas(static_cast<float>(i), 100.0f * std::cos(i * kToRadians / 2.0f)));
        }
        const Pen pen(kRedColor, 3.0f);
        g.DrawLines(&pen, points.data(), static_cast<INT>(points.size()));
        DrawDot(g, graph.ToCanvas(degrees, thickness * 100.0f), 8.0f, kResultColor);
    }

    void DrawInverseBindPanels(Graphics& g, const Frame& frame)
    {
        const Vertex& vertex = InverseBindVertex(frame);
        const Vector3 local = Skinning::TransformPoint(g_inverseBinds[Skinning::ForeArm], vertex.position);
        const Vector3 result = Skinning::SkinPosition(vertex, frame.skinMatrices);
        const Vector3 correct = Skinning::TransformPoint(frame.globals[Skinning::ForeArm], local);
        const float top = kUpperPanel.Y;

        DrawString(g, g_usesInverseBind ? L"SkinMatrix = Global × InverseBind" : L"SkinMatrix = Global（逆バインド行列なし）",
            kUpperPanel.X + 20.0f, top + 12.0f, 20.0f, g_usesInverseBind ? kTextColor : kRedColor, Align::Left, true);
        DrawValueRow(g, top + 58.0f, L"肘を曲げる角度", std::format(L"{:.0f}°", ElbowDegrees()), kTextColor);
        DrawValueRow(g, top + 100.0f, L"元の頂点 v（モデル空間）", FormatVector(vertex.position), kTextColor);
        if (g_usesInverseBind)
        {
            DrawValueRow(g, top + 142.0f, L"InverseBind × v（肘から見た位置）", FormatVector(local), kBoneColors[Skinning::ForeArm]);
            DrawValueRow(g, top + 184.0f, L"Global × InverseBind × v", FormatVector(result), kResultColor);
        }
        else
        {
            DrawValueRow(g, top + 142.0f, L"InverseBind × v（肘から見た位置）", L"計算しない", kRedColor);
            DrawValueRow(g, top + 184.0f, L"Global × v", FormatVector(result), kResultColor);
        }
        DrawValueRow(g, top + 226.0f, L"本来の位置とのずれ", std::format(L"{:.2f}", Skinning::Length(result - correct)),
            g_usesInverseBind ? kTextColor : kRedColor);

        DrawString(g, L"ForeArmのSkinMatrix", kLowerPanel.X + 20.0f, kLowerPanel.Y + 14.0f, 17.0f, kTextColor, Align::Left, true);
        const Matrix4& matrix = frame.skinMatrices[Skinning::ForeArm];
        const float matrixTop = kLowerPanel.Y + 52.0f;
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                DrawString(g, std::format(L"{:.2f}", AvoidNegativeZero(matrix.m[column][row])), kLowerPanel.X + 150.0f + 95.0f * column, matrixTop + 34.0f * row, 21.0f,
                    column == 3 && row < 3 ? kResultColor : kTextColor, Align::Right, true);
            }
        }
        for (const float side : { 0.0f, 1.0f })
        {
            const float x = kLowerPanel.X + 72.0f + 392.0f * side;
            const float hook = side == 0.0f ? 10.0f : -10.0f;
            const PointF bracket[] = { { x + hook, matrixTop - 4.0f }, { x, matrixTop - 4.0f }, { x, matrixTop + 138.0f }, { x + hook, matrixTop + 138.0f } };
            const Pen pen(kSubTextColor, 2.0f);
            g.DrawLines(&pen, bracket, 4);
        }
        DrawString(g, g_usesInverseBind ? L"角度が0°のときは単位行列になり、頂点は動きません。" : L"角度が0°でも、関節の位置（4.00）の分だけ頂点が動きます。",
            kLowerPanel.X + 20.0f, kLowerPanel.Y + 212.0f, 16.0f, g_usesInverseBind ? kSubTextColor : kRedColor);
    }

    // ------------------------------------------------------------
    // 画面全体
    // ------------------------------------------------------------
    std::wstring ModeDescription()
    {
        switch (g_mode)
        {
        case Mode::Follow:
            return g_isSkinned ? L"ボーンが動くと、スキニングによってメッシュの頂点も一緒に動きます。" : L"スキニングをしないと、ボーンだけが動き、メッシュは取り残されます。";
        case Mode::Weights:
            return g_isSmooth ? L"肘の周りでウェイトを少しずつ変えると、なめらかに曲がります。" : L"肘を境に1本のボーンだけへ割り当てると、境界が折れてしまいます。";
        case Mode::Blend:
            return g_isTwist ? L"大きくひねると、2つの変換結果の平均が中心に寄り、肘が細くつぶれます。" : L"2本のボーンで別々に変換した位置を、ウェイトの割合で混ぜます。";
        case Mode::InverseBind:
            return g_usesInverseBind ? L"逆バインド行列で「ボーンから見た位置」に直してから、現在の姿勢を掛けます。" : L"逆バインド行列を省くと、関節の位置が二重に足されて腕が崩れます。";
        }
        return {};
    }

    std::wstring OptionDescription()
    {
        switch (g_mode)
        {
        case Mode::Follow:      return L"C: スキニング あり / なし";
        case Mode::Weights:     return L"C: ウェイト なめらか / 境界で切り替え";
        case Mode::Blend:       return L"C: 曲げる / ひねる";
        case Mode::InverseBind: return L"C: 逆バインド行列 あり / なし";
        }
        return {};
    }

    void DrawOverlay(Graphics& g, const Frame& frame)
    {
        // 3D表示の部分だけを透明にする
        g.SetCompositingMode(CompositingModeSourceCopy);
        FillRect(g, kField, Color(0, 0, 0, 0));
        g.SetCompositingMode(CompositingModeSourceOver);

        DrawField(g, frame);

        DrawString(g, CurrentModeInfo().title, 40.0f, 20.0f, 30.0f, kTextColor, Align::Left, true);
        DrawString(g, ModeDescription(), 40.0f, 64.0f, 18.0f, kSubTextColor);
        if (g_paused)
        {
            DrawString(g, L"[一時停止中]", kCanvasWidth - 40.0f, 64.0f, 18.0f, kSubTextColor, Align::Right);
        }

        FillRect(g, kUpperPanel, kPanelColor);
        FillRect(g, kLowerPanel, kPanelColor);
        switch (g_mode)
        {
        case Mode::Follow:      DrawFollowPanels(g, frame); break;
        case Mode::Weights:     DrawWeightPanels(g, frame); break;
        case Mode::Blend:       DrawBlendPanels(g, frame); break;
        case Mode::InverseBind: DrawInverseBindPanels(g, frame); break;
        }

        DrawString(g, L"1: ボーンとメッシュ　　2: ウェイト　　3: LBS　　4: 逆バインド行列　　" + OptionDescription(), 40.0f, 662.0f, 16.0f, kSubTextColor);
        DrawString(g, L"ドラッグ: 視点　　←→: 少しずつ動かす　　Space: 一時停止 / 再開　　R: 最初から　　Esc: 終了", 40.0f, 687.0f, 16.0f, kSubTextColor);
    }

    // 基準の大きさ (1280x720) から、ウィンドウの大きさへの変換
    struct ViewTransform
    {
        float scale = 1.0f;
        float offsetX = 0.0f;
        float offsetY = 0.0f;

        PointF ToCanvas(const POINT& position) const
        {
            return PointF((position.x - offsetX) / scale, (position.y - offsetY) / scale);
        }
    };

    ViewTransform GetViewTransform(int width, int height)
    {
        ViewTransform result;
        result.scale = std::max(std::min(width / kCanvasWidth, height / kCanvasHeight), 0.01f);
        result.offsetX = (width - kCanvasWidth * result.scale) / 2.0f;
        result.offsetY = (height - kCanvasHeight * result.scale) / 2.0f;
        return result;
    }

    ViewTransform GetViewTransform(HWND hwnd)
    {
        RECT client = {};
        GetClientRect(hwnd, &client);
        return GetViewTransform(client.right, client.bottom);
    }

    void Render(int width, int height)
    {
        const Frame frame = CalculateFrame();
        const ViewTransform transform = GetViewTransform(width, height);

        // 文字やグラフをGDI+で画像に描く
        static std::vector<UINT32> pixels;
        pixels.resize(static_cast<size_t>(width) * height);
        {
            Bitmap bitmap(width, height, width * 4, PixelFormat32bppPARGB, reinterpret_cast<BYTE*>(pixels.data()));
            Graphics g(&bitmap);
            g.Clear(kBackgroundColor);
            g.SetSmoothingMode(SmoothingModeAntiAlias);
            g.SetTextRenderingHint(TextRenderingHintAntiAlias);
            g.TranslateTransform(transform.offsetX, transform.offsetY);
            g.ScaleTransform(transform.scale, transform.scale);
            DrawOverlay(g, frame);
        }

        GLRenderer::Scene scene;
        scene.meshIndex = frame.meshIndex;
        scene.skinMatrices = frame.skinMatrices;
        scene.view = frame.view;
        scene.projection = frame.projection;
        scene.viewport = {
            static_cast<int>(std::round(transform.offsetX + kField.X * transform.scale)),
            static_cast<int>(std::round(transform.offsetY + kField.Y * transform.scale)),
            static_cast<int>(std::round(kField.Width * transform.scale)),
            static_cast<int>(std::round(kField.Height * transform.scale)),
        };
        scene.background = { kPanelColor.GetR() / 255.0f, kPanelColor.GetG() / 255.0f, kPanelColor.GetB() / 255.0f };
        g_renderer.Draw(width, height, scene, pixels.data());
    }

    void InitializeScene(HWND hwnd)
    {
        g_meshes = { Skinning::CreateArmMesh(true), Skinning::CreateArmMesh(false) };
        g_inverseBinds = Skinning::CalculateInverseBindMatrices();

        GLRenderer::Color3 boneColors[Skinning::BoneCount];
        for (int bone = 0; bone < Skinning::BoneCount; ++bone)
        {
            boneColors[bone] = { kBoneColors[bone].GetR() / 255.0f, kBoneColors[bone].GetG() / 255.0f, kBoneColors[bone].GetB() / 255.0f };
        }
        g_renderer.Initialize(hwnd, g_meshes, boneColors);
    }

    // ------------------------------------------------------------
    // ウィンドウ
    // ------------------------------------------------------------
    void OnKeyDown(HWND hwnd, WPARAM key)
    {
        switch (key)
        {
        case '1': ChangeMode(Mode::Follow); break;
        case '2': ChangeMode(Mode::Weights); break;
        case '3': ChangeMode(Mode::Blend); break;
        case '4': ChangeMode(Mode::InverseBind); break;
        case 'C': ToggleOption(); break;
        case 'R': Reset(); break;
        case VK_LEFT: StepProgress(-1); break;
        case VK_RIGHT: StepProgress(1); break;
        case VK_SPACE: g_paused = !g_paused; break;
        case VK_ESCAPE: DestroyWindow(hwnd); break;
        }
    }

    LRESULT CALLBACK WindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
    {
        switch (message)
        {
        case WM_KEYDOWN:
            OnKeyDown(hwnd, wParam);
            return 0;
        case WM_LBUTTONDOWN:
        {
            const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
            if (kField.Contains(GetViewTransform(hwnd).ToCanvas(position)))
            {
                g_dragging = true;
                g_dragPosition = position;
                SetCapture(hwnd);
            }
            return 0;
        }
        case WM_MOUSEMOVE:
            if (g_dragging)
            {
                const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
                const float degreesPerPixel = 0.4f / GetViewTransform(hwnd).scale;
                RotateView((position.x - g_dragPosition.x) * degreesPerPixel, (position.y - g_dragPosition.y) * degreesPerPixel);
                g_dragPosition = position;
            }
            return 0;
        case WM_LBUTTONUP:
            if (g_dragging)
            {
                ReleaseCapture();
            }
            return 0;
        case WM_CAPTURECHANGED:
            g_dragging = false;
            return 0;
        case WM_ERASEBKGND:
            return 1; // 背景もOpenGLで描くので消去しない
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        }
        return DefWindowProcW(hwnd, message, wParam, lParam);
    }

    HWND CreateMainWindow(HINSTANCE instance)
    {
        WNDCLASSEXW wc = { sizeof(wc) };
        wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
        wc.lpfnWndProc = WindowProc;
        wc.hInstance = instance;
        wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        wc.lpszClassName = L"SkinningSampleWindow";
        if (!RegisterClassExW(&wc))
        {
            return nullptr;
        }

        // 描画領域が1280x720 (画面の拡大率を考慮) になるウィンドウサイズを求める
        const UINT dpi = GetDpiForSystem();
        RECT rect = { 0, 0,
            MulDiv(static_cast<int>(kCanvasWidth), dpi, 96),
            MulDiv(static_cast<int>(kCanvasHeight), dpi, 96) };
        AdjustWindowRectExForDpi(&rect, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);

        return CreateWindowExW(0, wc.lpszClassName, L"スキニング（Skinning）のサンプル", WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left, rect.bottom - rect.top,
            nullptr, nullptr, instance, nullptr);
    }

    int RunMainLoop(HWND hwnd)
    {
        using Clock = std::chrono::steady_clock;
        auto previousTime = Clock::now();

        while (true)
        {
            MSG msg;
            while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
            {
                if (msg.message == WM_QUIT)
                {
                    return static_cast<int>(msg.wParam);
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }

            // 前のフレームからの経過秒数。ウィンドウ移動中などで
            // 長く止まったときに値が飛ばないよう、上限を設ける。
            const auto currentTime = Clock::now();
            const float deltaTime = std::chrono::duration<float>(currentTime - previousTime).count();
            previousTime = currentTime;
            Update(std::min(deltaTime, 0.1f));

            RECT client = {};
            if (GetClientRect(hwnd, &client) && client.right > 0 && client.bottom > 0) // 最小化中は大きさが0になる
            {
                Render(client.right, client.bottom);
                g_renderer.Present();
            }

            // 画面の更新タイミングまで待つ
            if (FAILED(DwmFlush()))
            {
                Sleep(16);
            }
        }
    }

    void ShowError(const std::exception& error)
    {
        const std::string text = error.what();
        std::wstring message(MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0), L'\0');
        MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), message.data(), static_cast<int>(message.size()));
        MessageBoxW(nullptr, message.c_str(), L"スキニングのサンプル", MB_ICONERROR);
    }
}

int WINAPI wWinMain(_In_ HINSTANCE instance, _In_opt_ HINSTANCE, _In_ PWSTR, _In_ int showCommand)
{
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    ULONG_PTR gdiplusToken = 0;
    const GdiplusStartupInput startupInput;
    if (GdiplusStartup(&gdiplusToken, &startupInput, nullptr) != Ok)
    {
        return 1;
    }

    int result = 1;
    if (const HWND hwnd = CreateMainWindow(instance))
    {
        try
        {
            InitializeScene(hwnd);
            ShowWindow(hwnd, showCommand);
            result = RunMainLoop(hwnd);
        }
        catch (const std::exception& error)
        {
            ShowError(error);
        }
        g_renderer.Finalize();
    }

    GdiplusShutdown(gdiplusToken);
    return result;
}
