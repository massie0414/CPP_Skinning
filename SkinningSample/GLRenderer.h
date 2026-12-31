// OpenGLの描画。スキニングは頂点シェーダー (kSkinningVertexShader) で行います。
//
// OpenGL 3.3以降の関数はopengl32.libに含まれないため、wglGetProcAddressで取得しています。

#pragma once

#include <windows.h>
#include <GL/gl.h>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "Skinning.h"

#pragma comment(lib, "opengl32.lib")

namespace GLRenderer
{
    using Skinning::BoneMatrices;
    using Skinning::Matrix4;

    // ------------------------------------------------------------
    // シェーダー
    // ------------------------------------------------------------
    inline constexpr char kSkinningVertexShader[] = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in ivec4 boneIndex;
layout(location = 3) in vec4 weight;

uniform mat4 boneMatrix[4]; // 逆バインド行列を掛けたスキニング行列
uniform vec3 boneColor[4];
uniform mat4 view;
uniform mat4 projection;

out vec3 worldNormal;
out vec3 weightColor;

void main()
{
    vec4 p = vec4(position, 1.0);
    vec4 skinned =
        weight.x * (boneMatrix[boneIndex.x] * p) +
        weight.y * (boneMatrix[boneIndex.y] * p) +
        weight.z * (boneMatrix[boneIndex.z] * p) +
        weight.w * (boneMatrix[boneIndex.w] * p);
    gl_Position = projection * view * skinned;

    // 法線は平行移動の影響を受けないように、wを0にして同じ計算をする
    vec4 n = vec4(normal, 0.0);
    worldNormal = (
        weight.x * (boneMatrix[boneIndex.x] * n) +
        weight.y * (boneMatrix[boneIndex.y] * n) +
        weight.z * (boneMatrix[boneIndex.z] * n) +
        weight.w * (boneMatrix[boneIndex.w] * n)).xyz;

    // ボーンの色をウェイトで混ぜて、影響の割合を色で見えるようにする
    weightColor =
        weight.x * boneColor[boneIndex.x] +
        weight.y * boneColor[boneIndex.y] +
        weight.z * boneColor[boneIndex.z] +
        weight.w * boneColor[boneIndex.w];
}
)";

    inline constexpr char kSkinningFragmentShader[] = R"(#version 330 core
in vec3 worldNormal;
in vec3 weightColor;
uniform vec4 lineColor; // aが0ならメッシュ、それ以外は線の色
out vec4 color;

void main()
{
    if (lineColor.a > 0.0)
    {
        color = lineColor;
        return;
    }
    vec3 n = worldNormal / max(length(worldNormal), 0.0001);
    float light = max(dot(n, normalize(vec3(-0.3, 0.8, 0.7))), 0.0);
    color = vec4(weightColor * (0.42 + 0.58 * light), 1.0);
}
)";

    // 文字やグラフを描いた画像を、画面全体に重ねる
    inline constexpr char kOverlayVertexShader[] = R"(#version 330 core
out vec2 uv;
void main()
{
    vec2 p = vec2(gl_VertexID & 1, gl_VertexID >> 1);
    uv = vec2(p.x, 1.0 - p.y);
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";

    inline constexpr char kOverlayFragmentShader[] = R"(#version 330 core
in vec2 uv;
uniform sampler2D image;
out vec4 color;
void main() { color = texture(image, uv); }
)";

    // ------------------------------------------------------------
    // OpenGL 1.1より後に追加された定数と関数
    // ------------------------------------------------------------
    inline constexpr GLenum kBgra = 0x80E1;
    inline constexpr GLenum kClampToEdge = 0x812F;
    inline constexpr GLenum kArrayBuffer = 0x8892;
    inline constexpr GLenum kElementArrayBuffer = 0x8893;
    inline constexpr GLenum kStaticDraw = 0x88E4;
    inline constexpr GLenum kFragmentShaderType = 0x8B30;
    inline constexpr GLenum kVertexShaderType = 0x8B31;
    inline constexpr GLenum kCompileStatus = 0x8B81;
    inline constexpr GLenum kLinkStatus = 0x8B82;
    inline constexpr GLenum kReadFramebuffer = 0x8CA8;
    inline constexpr GLenum kDrawFramebuffer = 0x8CA9;
    inline constexpr GLenum kFramebuffer = 0x8D40;
    inline constexpr GLenum kRenderbuffer = 0x8D41;
    inline constexpr GLenum kColorAttachment = 0x8CE0;
    inline constexpr GLenum kDepthAttachment = 0x8D00;
    inline constexpr GLenum kFramebufferComplete = 0x8CD5;
    inline constexpr GLenum kDepthComponent24 = 0x81A6;
    inline constexpr GLenum kMultisample = 0x809D;

#define GL_FUNCTIONS(X) \
    X(GLuint, CreateShader, (GLenum)) \
    X(void, ShaderSource, (GLuint, GLsizei, const char* const*, const GLint*)) \
    X(void, CompileShader, (GLuint)) \
    X(void, GetShaderiv, (GLuint, GLenum, GLint*)) \
    X(void, GetShaderInfoLog, (GLuint, GLsizei, GLsizei*, char*)) \
    X(void, DeleteShader, (GLuint)) \
    X(GLuint, CreateProgram, ()) \
    X(void, AttachShader, (GLuint, GLuint)) \
    X(void, LinkProgram, (GLuint)) \
    X(void, GetProgramiv, (GLuint, GLenum, GLint*)) \
    X(void, GetProgramInfoLog, (GLuint, GLsizei, GLsizei*, char*)) \
    X(void, UseProgram, (GLuint)) \
    X(GLint, GetUniformLocation, (GLuint, const char*)) \
    X(void, UniformMatrix4fv, (GLint, GLsizei, GLboolean, const GLfloat*)) \
    X(void, Uniform3fv, (GLint, GLsizei, const GLfloat*)) \
    X(void, Uniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat)) \
    X(void, GenVertexArrays, (GLsizei, GLuint*)) \
    X(void, BindVertexArray, (GLuint)) \
    X(void, GenBuffers, (GLsizei, GLuint*)) \
    X(void, BindBuffer, (GLenum, GLuint)) \
    X(void, BufferData, (GLenum, ptrdiff_t, const void*, GLenum)) \
    X(void, EnableVertexAttribArray, (GLuint)) \
    X(void, VertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*)) \
    X(void, VertexAttribIPointer, (GLuint, GLint, GLenum, GLsizei, const void*)) \
    X(void, GenFramebuffers, (GLsizei, GLuint*)) \
    X(void, BindFramebuffer, (GLenum, GLuint)) \
    X(void, FramebufferRenderbuffer, (GLenum, GLenum, GLenum, GLuint)) \
    X(GLenum, CheckFramebufferStatus, (GLenum)) \
    X(void, BlitFramebuffer, (GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum)) \
    X(void, GenRenderbuffers, (GLsizei, GLuint*)) \
    X(void, BindRenderbuffer, (GLenum, GLuint)) \
    X(void, RenderbufferStorageMultisample, (GLenum, GLsizei, GLenum, GLsizei, GLsizei))

#define X(result, name, arguments) inline result(APIENTRY* gl##name) arguments = nullptr;
    GL_FUNCTIONS(X)
#undef X

    // ------------------------------------------------------------
    // 描画クラス
    // ------------------------------------------------------------
    struct Color3
    {
        float r;
        float g;
        float b;
    };

    // 左上を原点とするピクセル単位の範囲
    struct PixelRect
    {
        int x;
        int y;
        int width;
        int height;
    };

    // 3D表示に必要な情報
    struct Scene
    {
        int meshIndex = 0;
        BoneMatrices skinMatrices;
        Matrix4 view;
        Matrix4 projection;
        PixelRect viewport = {};
        Color3 background = {};
    };

    class Renderer
    {
    public:
        // OpenGLの準備をする。失敗したらstd::runtime_errorを投げる。
        void Initialize(HWND hwnd, const std::vector<Skinning::Mesh>& meshes, const Color3 (&boneColors)[Skinning::BoneCount])
        {
            m_hwnd = hwnd;
            m_dc = GetDC(hwnd);
            CreateContext();
            LoadFunctions();

            m_skinningProgram = CreateProgram(kSkinningVertexShader, kSkinningFragmentShader);
            m_overlayProgram = CreateProgram(kOverlayVertexShader, kOverlayFragmentShader);

            glUseProgram(m_skinningProgram);
            glUniform3fv(Uniform("boneColor"), Skinning::BoneCount, &boneColors[0].r);

            for (const Skinning::Mesh& mesh : meshes)
            {
                m_meshes.push_back(CreateMeshBuffer(mesh));
            }
            m_grid = CreateMeshBuffer(CreateGrid());

            glGenVertexArrays(1, &m_overlayVertexArray);
            glGenTextures(1, &m_overlayTexture);
            glBindTexture(GL_TEXTURE_2D, m_overlayTexture);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, kClampToEdge);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, kClampToEdge);

            glGenFramebuffers(1, &m_framebuffer);
            glGenRenderbuffers(1, &m_colorBuffer);
            glGenRenderbuffers(1, &m_depthBuffer);
        }

        void Finalize()
        {
            wglMakeCurrent(nullptr, nullptr);
            if (m_context)
            {
                wglDeleteContext(m_context); // バッファーなども一緒に解放される
            }
            if (m_dc)
            {
                ReleaseDC(m_hwnd, m_dc);
            }
            m_context = nullptr;
            m_dc = nullptr;
        }

        // 3D表示を描き、その上にoverlay (乗算済みアルファのBGRA、上の行から順) を重ねる
        void Draw(int width, int height, const Scene& scene, const void* overlay)
        {
            ResizeFramebuffer(width, height);
            glBindFramebuffer(kFramebuffer, m_framebuffer);

            DrawScene(height, scene);
            DrawOverlay(width, height, overlay);

            // アンチエイリアス用のバッファーから画面へコピーする
            glBindFramebuffer(kReadFramebuffer, m_framebuffer);
            glBindFramebuffer(kDrawFramebuffer, 0);
            glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        }

        void Present() const
        {
            SwapBuffers(m_dc);
        }

        GLuint Framebuffer() const { return m_framebuffer; }

    private:
        struct MeshBuffer
        {
            GLuint triangleArray = 0;
            GLuint lineArray = 0;
            GLsizei triangleCount = 0;
            GLsizei lineCount = 0;
        };

        void CreateContext()
        {
            PIXELFORMATDESCRIPTOR descriptor = { sizeof(descriptor), 1 };
            descriptor.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
            descriptor.iPixelType = PFD_TYPE_RGBA;
            descriptor.cColorBits = 32;
            const int format = ChoosePixelFormat(m_dc, &descriptor);
            if (!format || !SetPixelFormat(m_dc, format, &descriptor))
            {
                throw std::runtime_error("ピクセルフォーマットを設定できませんでした。");
            }

            m_context = wglCreateContext(m_dc);
            if (!m_context || !wglMakeCurrent(m_dc, m_context))
            {
                throw std::runtime_error("OpenGLを初期化できませんでした。");
            }

            int major = 0;
            int minor = 0;
            const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
            if (!version || sscanf_s(version, "%d.%d", &major, &minor) != 2 || major * 10 + minor < 33)
            {
                throw std::runtime_error("OpenGL 3.3以降に対応したグラフィックスドライバーが必要です。");
            }
        }

        static void LoadFunctions()
        {
#define X(result, name, arguments) \
            gl##name = reinterpret_cast<result(APIENTRY*) arguments>(reinterpret_cast<void*>(wglGetProcAddress("gl" #name))); \
            if (!gl##name) { throw std::runtime_error("OpenGLの関数を取得できませんでした: gl" #name); }
            GL_FUNCTIONS(X)
#undef X
        }

        static GLuint CompileShader(GLenum type, const char* source)
        {
            const GLuint shader = glCreateShader(type);
            glShaderSource(shader, 1, &source, nullptr);
            glCompileShader(shader);
            GLint succeeded = 0;
            glGetShaderiv(shader, kCompileStatus, &succeeded);
            if (!succeeded)
            {
                char log[1024] = {};
                glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
                throw std::runtime_error(std::string("シェーダーをコンパイルできませんでした。\n") + log);
            }
            return shader;
        }

        static GLuint CreateProgram(const char* vertexSource, const char* fragmentSource)
        {
            const GLuint vertexShader = CompileShader(kVertexShaderType, vertexSource);
            const GLuint fragmentShader = CompileShader(kFragmentShaderType, fragmentSource);
            const GLuint program = glCreateProgram();
            glAttachShader(program, vertexShader);
            glAttachShader(program, fragmentShader);
            glLinkProgram(program);
            glDeleteShader(vertexShader);
            glDeleteShader(fragmentShader);
            GLint succeeded = 0;
            glGetProgramiv(program, kLinkStatus, &succeeded);
            if (!succeeded)
            {
                char log[1024] = {};
                glGetProgramInfoLog(program, sizeof(log), nullptr, log);
                throw std::runtime_error(std::string("シェーダーをリンクできませんでした。\n") + log);
            }
            return program;
        }

        GLint Uniform(const char* name) const
        {
            return glGetUniformLocation(m_skinningProgram, name);
        }

        // 床の格子。動かないので、どの頂点も0番のボーンだけに割り当てる。
        static Skinning::Mesh CreateGrid()
        {
            Skinning::Mesh grid;
            const auto addLine = [&grid](Skinning::Vector3 a, Skinning::Vector3 b)
            {
                for (const Skinning::Vector3& position : { a, b })
                {
                    Skinning::Vertex vertex;
                    vertex.position = position;
                    vertex.weight[0] = 1.0f;
                    grid.lines.push_back(static_cast<unsigned int>(grid.vertices.size()));
                    grid.vertices.push_back(vertex);
                }
            };
            constexpr float y = -1.4f;
            for (int i = 0; i <= 20; ++i)
            {
                addLine({ i - 2.0f, y, -5.0f }, { i - 2.0f, y, 5.0f });
            }
            for (int i = -5; i <= 5; ++i)
            {
                addLine({ -2.0f, y, static_cast<float>(i) }, { 18.0f, y, static_cast<float>(i) });
            }
            return grid;
        }

        static MeshBuffer CreateMeshBuffer(const Skinning::Mesh& mesh)
        {
            GLuint vertexBuffer = 0;
            glGenBuffers(1, &vertexBuffer);
            glBindBuffer(kArrayBuffer, vertexBuffer);
            glBufferData(kArrayBuffer, mesh.vertices.size() * sizeof(Skinning::Vertex), mesh.vertices.data(), kStaticDraw);

            MeshBuffer result;
            result.triangleArray = CreateVertexArray(vertexBuffer, mesh.triangles);
            result.triangleCount = static_cast<GLsizei>(mesh.triangles.size());
            result.lineArray = CreateVertexArray(vertexBuffer, mesh.lines);
            result.lineCount = static_cast<GLsizei>(mesh.lines.size());
            return result;
        }

        static GLuint CreateVertexArray(GLuint vertexBuffer, const std::vector<unsigned int>& indices)
        {
            using Skinning::Vertex;
            const auto offset = [](size_t bytes) { return reinterpret_cast<const void*>(bytes); };

            GLuint vertexArray = 0;
            glGenVertexArrays(1, &vertexArray);
            glBindVertexArray(vertexArray);
            glBindBuffer(kArrayBuffer, vertexBuffer);
            for (GLuint location = 0; location < 4; ++location)
            {
                glEnableVertexAttribArray(location);
            }
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), offset(offsetof(Vertex, position)));
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), offset(offsetof(Vertex, normal)));
            glVertexAttribIPointer(2, 4, GL_INT, sizeof(Vertex), offset(offsetof(Vertex, boneIndex))); // 整数のまま渡す
            glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex), offset(offsetof(Vertex, weight)));

            GLuint indexBuffer = 0;
            glGenBuffers(1, &indexBuffer);
            glBindBuffer(kElementArrayBuffer, indexBuffer);
            glBufferData(kElementArrayBuffer, indices.size() * sizeof(unsigned int), indices.data(), kStaticDraw);
            return vertexArray;
        }

        void ResizeFramebuffer(int width, int height)
        {
            if (width == m_width && height == m_height)
            {
                return;
            }
            m_width = width;
            m_height = height;

            constexpr GLsizei samples = 4;
            glBindFramebuffer(kFramebuffer, m_framebuffer);
            glBindRenderbuffer(kRenderbuffer, m_colorBuffer);
            glRenderbufferStorageMultisample(kRenderbuffer, samples, GL_RGBA8, width, height);
            glFramebufferRenderbuffer(kFramebuffer, kColorAttachment, kRenderbuffer, m_colorBuffer);
            glBindRenderbuffer(kRenderbuffer, m_depthBuffer);
            glRenderbufferStorageMultisample(kRenderbuffer, samples, kDepthComponent24, width, height);
            glFramebufferRenderbuffer(kFramebuffer, kDepthAttachment, kRenderbuffer, m_depthBuffer);
            if (glCheckFramebufferStatus(kFramebuffer) != kFramebufferComplete)
            {
                throw std::runtime_error("描画用のバッファーを作成できませんでした。");
            }

            glBindTexture(GL_TEXTURE_2D, m_overlayTexture);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, kBgra, GL_UNSIGNED_BYTE, nullptr);
        }

        void DrawScene(int height, const Scene& scene) const
        {
            glEnable(kMultisample);
            glEnable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);
            glViewport(scene.viewport.x, height - scene.viewport.y - scene.viewport.height, scene.viewport.width, scene.viewport.height);
            glClearColor(scene.background.r, scene.background.g, scene.background.b, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

            glUseProgram(m_skinningProgram);
            glUniformMatrix4fv(Uniform("view"), 1, GL_FALSE, &scene.view.m[0][0]);
            glUniformMatrix4fv(Uniform("projection"), 1, GL_FALSE, &scene.projection.m[0][0]);

            const BoneMatrices identity;
            glUniformMatrix4fv(Uniform("boneMatrix"), Skinning::BoneCount, GL_FALSE, &identity[0].m[0][0]);
            glUniform4f(Uniform("lineColor"), 0.23f, 0.26f, 0.33f, 1.0f);
            glBindVertexArray(m_grid.lineArray);
            glDrawElements(GL_LINES, m_grid.lineCount, GL_UNSIGNED_INT, nullptr);

            // メッシュ。線が隠れないように、面を少しだけ奥にずらす。
            const MeshBuffer& mesh = m_meshes[scene.meshIndex];
            glUniformMatrix4fv(Uniform("boneMatrix"), Skinning::BoneCount, GL_FALSE, &scene.skinMatrices[0].m[0][0]);
            glUniform4f(Uniform("lineColor"), 0.0f, 0.0f, 0.0f, 0.0f);
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(1.0f, 1.0f);
            glBindVertexArray(mesh.triangleArray);
            glDrawElements(GL_TRIANGLES, mesh.triangleCount, GL_UNSIGNED_INT, nullptr);
            glDisable(GL_POLYGON_OFFSET_FILL);

            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glUniform4f(Uniform("lineColor"), 0.05f, 0.06f, 0.09f, 0.45f);
            glBindVertexArray(mesh.lineArray);
            glDrawElements(GL_LINES, mesh.lineCount, GL_UNSIGNED_INT, nullptr);
        }

        void DrawOverlay(int width, int height, const void* overlay) const
        {
            glViewport(0, 0, width, height);
            glDisable(GL_DEPTH_TEST);
            glEnable(GL_BLEND);
            glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA); // 色にはアルファが掛けてある

            glUseProgram(m_overlayProgram);
            glBindTexture(GL_TEXTURE_2D, m_overlayTexture);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, kBgra, GL_UNSIGNED_BYTE, overlay);
            glBindVertexArray(m_overlayVertexArray);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }

        HWND m_hwnd = nullptr;
        HDC m_dc = nullptr;
        HGLRC m_context = nullptr;
        GLuint m_skinningProgram = 0;
        GLuint m_overlayProgram = 0;
        std::vector<MeshBuffer> m_meshes;
        MeshBuffer m_grid;
        GLuint m_overlayVertexArray = 0;
        GLuint m_overlayTexture = 0;
        GLuint m_framebuffer = 0;
        GLuint m_colorBuffer = 0;
        GLuint m_depthBuffer = 0;
        int m_width = 0;
        int m_height = 0;
    };

#undef GL_FUNCTIONS
}
