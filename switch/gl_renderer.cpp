// OpenGL ES 2 (EGL) presentation backend for the Switch frontend.
#include "gl_renderer.h"

#include <switch.h>
#include <EGL/egl.h>
#include <GLES2/gl2.h>

#include "../src/frontend.h"
#include "font8x8.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

struct QuadVertex { float x, y, u, v; };

GLuint compile_shader(GLenum type, const char* src, std::string& err) {
    const GLuint sh = glCreateShader(type);
    if (!sh) {
        err = "glCreateShader failed";
        return 0;
    }
    glShaderSource(sh, 1, &src, nullptr);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512] = {};
        GLsizei len = 0;
        glGetShaderInfoLog(sh, sizeof(log) - 1, &len, log);
        err = std::string("shader compile failed: ") + log;
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

GLuint link_program(const char* vs_src, const char* fs_src, std::string& err) {
    const GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src, err);
    if (!vs) return 0;
    const GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src, err);
    if (!fs) {
        glDeleteShader(vs);
        return 0;
    }
    const GLuint prog = glCreateProgram();
    if (!prog) {
        glDeleteShader(vs);
        glDeleteShader(fs);
        err = "glCreateProgram failed";
        return 0;
    }
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512] = {};
        GLsizei len = 0;
        glGetProgramInfoLog(prog, sizeof(log) - 1, &len, log);
        err = std::string("program link failed: ") + log;
        glDeleteProgram(prog);
        return 0;
    }
    return prog;
}

const char* kVertexShader =
    "attribute vec2 a_pos;\n"
    "attribute vec2 a_uv;\n"
    "varying vec2 v_uv;\n"
    "void main() {\n"
    "    v_uv = a_uv;\n"
    "    gl_Position = vec4(a_pos, 0.0, 1.0);\n"
    "}\n";

// gs.out pixels are 0x00RRGGBB little-endian in memory as [B,G,R,A=0], so GL_RGBA gives
// (r=B, g=G, b=R). Swizzle back to RGB with opaque alpha.
const char* kMainFragmentShader =
    "precision mediump float;\n"
    "varying vec2 v_uv;\n"
    "uniform sampler2D u_tex;\n"
    "void main() {\n"
    "    vec4 c = texture2D(u_tex, v_uv);\n"
    "    gl_FragColor = vec4(c.b, c.g, c.r, 1.0);\n"
    "}\n";

const char* kOverlayFragmentShader =
    "precision mediump float;\n"
    "varying vec2 v_uv;\n"
    "uniform sampler2D u_tex;\n"
    "uniform vec4 u_color;\n"
    "void main() {\n"
    "    float a = texture2D(u_tex, v_uv).a;\n"
    "    gl_FragColor = vec4(u_color.rgb, u_color.a * a);\n"
    "}\n";

// Builds two triangles for a top-left-origin pixel rectangle. Texture v=0 is the top row.
void build_quad(QuadVertex* q, float px, float py, float pw, float ph, int w, int h) {
    const float l = (px / (float)w) * 2.0f - 1.0f;
    const float r = ((px + pw) / (float)w) * 2.0f - 1.0f;
    const float t = 1.0f - (py / (float)h) * 2.0f;
    const float b = 1.0f - ((py + ph) / (float)h) * 2.0f;
    q[0] = {l, t, 0.0f, 0.0f};
    q[1] = {l, b, 0.0f, 1.0f};
    q[2] = {r, b, 1.0f, 1.0f};
    q[3] = {l, t, 0.0f, 0.0f};
    q[4] = {r, b, 1.0f, 1.0f};
    q[5] = {r, t, 1.0f, 0.0f};
}

}  // namespace

struct SwitchGlRenderer::Impl {
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLSurface surface = EGL_NO_SURFACE;
    EGLContext context = EGL_NO_CONTEXT;
    bool current = false;
    int width = 0, height = 0;

    GLuint main_prog = 0, overlay_prog = 0;
    GLint main_pos = -1, main_uv = -1, main_tex = -1;
    GLint overlay_pos = -1, overlay_uv = -1, overlay_tex = -1, overlay_color = -1;

    GLuint tex = 0;
    int tex_w = 0, tex_h = 0;
    GLuint overlay_texture = 0;
    int overlay_w = 0, overlay_h = 0;
    std::vector<u8> overlay_px;

    std::string error;

    void cleanup_gl() {
        if (tex) glDeleteTextures(1, &tex);
        if (overlay_texture) glDeleteTextures(1, &overlay_texture);
        if (main_prog) glDeleteProgram(main_prog);
        if (overlay_prog) glDeleteProgram(overlay_prog);
        tex = overlay_texture = 0;
        tex_w = tex_h = overlay_w = overlay_h = 0;
        main_prog = overlay_prog = 0;
        main_pos = main_uv = main_tex = -1;
        overlay_pos = overlay_uv = overlay_tex = overlay_color = -1;
        overlay_px.clear();
    }

    void cleanup() {
        if (display != EGL_NO_DISPLAY) {
            if (current && context != EGL_NO_CONTEXT) cleanup_gl();
            if (current) eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            current = false;
            if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);
            if (surface != EGL_NO_SURFACE) eglDestroySurface(display, surface);
            eglTerminate(display);
        }
        display = EGL_NO_DISPLAY;
        surface = EGL_NO_SURFACE;
        context = EGL_NO_CONTEXT;
        width = height = 0;
    }
};

SwitchGlRenderer::SwitchGlRenderer() : impl_(new Impl()) {}
SwitchGlRenderer::~SwitchGlRenderer() {
    shutdown();
    delete impl_;
    impl_ = nullptr;
}

bool SwitchGlRenderer::ready() const {
    return impl_ && impl_->display != EGL_NO_DISPLAY && impl_->surface != EGL_NO_SURFACE &&
           impl_->context != EGL_NO_CONTEXT && impl_->main_prog != 0 && impl_->overlay_prog != 0 &&
           impl_->tex != 0 && impl_->overlay_texture != 0;
}
int SwitchGlRenderer::width() const { return impl_ ? impl_->width : 0; }
int SwitchGlRenderer::height() const { return impl_ ? impl_->height : 0; }
const std::string& SwitchGlRenderer::error() const { return impl_->error; }

void SwitchGlRenderer::shutdown() {
    if (!impl_) return;
    impl_->cleanup();
}

bool SwitchGlRenderer::init() {
    if (!impl_) return false;
    Impl& x = *impl_;
    x.cleanup();
    x.error.clear();

    auto fail = [&](const char* msg) -> bool {
        if (x.error.empty()) x.error = msg;
        x.cleanup();
        return false;
    };

    x.display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (x.display == EGL_NO_DISPLAY) return fail("eglGetDisplay failed");
    if (!eglInitialize(x.display, nullptr, nullptr)) return fail("eglInitialize failed");
    if (!eglBindAPI(EGL_OPENGL_ES_API)) return fail("eglBindAPI(OpenGL ES) failed");

    EGLConfig config = nullptr;
    EGLint configs = 0;
    const EGLint config_attrs[] = {
        EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
        EGL_NONE,
    };
    if (!eglChooseConfig(x.display, config_attrs, &config, 1, &configs) || configs < 1) {
        const EGLint minimal_attrs[] = {
            EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
            EGL_NONE,
        };
        if (!eglChooseConfig(x.display, minimal_attrs, &config, 1, &configs) || configs < 1)
            return fail("eglChooseConfig found no OpenGL ES 2 config");
    }

    x.surface = eglCreateWindowSurface(x.display, config, nwindowGetDefault(), nullptr);
    if (x.surface == EGL_NO_SURFACE) return fail("eglCreateWindowSurface failed");

    const EGLint ctx_attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE};
    x.context = eglCreateContext(x.display, config, EGL_NO_CONTEXT, ctx_attrs);
    if (x.context == EGL_NO_CONTEXT) return fail("eglCreateContext failed");
    if (!eglMakeCurrent(x.display, x.surface, x.surface, x.context)) return fail("eglMakeCurrent failed");
    x.current = true;

    EGLint w = 0, h = 0;
    if (!eglQuerySurface(x.display, x.surface, EGL_WIDTH, &w) || !eglQuerySurface(x.display, x.surface, EGL_HEIGHT, &h) ||
        w <= 0 || h <= 0)
        return fail("eglQuerySurface failed");
    x.width = w;
    x.height = h;
    eglSwapInterval(x.display, 1);

    x.main_prog = link_program(kVertexShader, kMainFragmentShader, x.error);
    if (!x.main_prog) return fail("main shader failed");
    x.overlay_prog = link_program(kVertexShader, kOverlayFragmentShader, x.error);
    if (!x.overlay_prog) return fail("overlay shader failed");
    x.main_pos = glGetAttribLocation(x.main_prog, "a_pos");
    x.main_uv = glGetAttribLocation(x.main_prog, "a_uv");
    x.main_tex = glGetUniformLocation(x.main_prog, "u_tex");
    x.overlay_pos = glGetAttribLocation(x.overlay_prog, "a_pos");
    x.overlay_uv = glGetAttribLocation(x.overlay_prog, "a_uv");
    x.overlay_tex = glGetUniformLocation(x.overlay_prog, "u_tex");
    x.overlay_color = glGetUniformLocation(x.overlay_prog, "u_color");
    if (x.main_pos < 0 || x.main_uv < 0 || x.main_tex < 0 || x.overlay_pos < 0 || x.overlay_uv < 0 ||
        x.overlay_tex < 0 || x.overlay_color < 0)
        return fail("shader attributes/uniforms missing");

    glGenTextures(1, &x.tex);
    glGenTextures(1, &x.overlay_texture);
    if (!x.tex || !x.overlay_texture) return fail("glGenTextures failed");
    glBindTexture(GL_TEXTURE_2D, x.tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, x.overlay_texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D, 0);
    return true;
}

bool SwitchGlRenderer::present(const u32* src, int sw, int sh, int aspect, int filter, int fps, bool show_fps) {
    if (!ready()) return false;
    Impl& x = *impl_;
    if (!x.current) {
        if (!eglMakeCurrent(x.display, x.surface, x.surface, x.context)) return false;
        x.current = true;
    }
    const int W = x.width, H = x.height;
    if (W <= 0 || H <= 0) return false;

    glViewport(0, 0, W, H);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    const bool has_picture = src && sw > 0 && sh > 0;
    if (has_picture) {
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, x.tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        const GLint gl_filter = filter == frontend::kFilterNearest ? GL_NEAREST : GL_LINEAR;
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, gl_filter);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, gl_filter);
        if (sw != x.tex_w || sh != x.tex_h) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, sw, sh, 0, GL_RGBA, GL_UNSIGNED_BYTE, src);
            x.tex_w = sw;
            x.tex_h = sh;
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, sw, sh, GL_RGBA, GL_UNSIGNED_BYTE, src);
        }

        const frontend::Rect r = frontend::fit_picture(W, H, aspect);
        QuadVertex q[6];
        build_quad(q, (float)r.x, (float)r.y, (float)r.w, (float)r.h, W, H);
        glUseProgram(x.main_prog);
        glUniform1i(x.main_tex, 0);
        glBindTexture(GL_TEXTURE_2D, x.tex);
        glEnableVertexAttribArray((GLuint)x.main_pos);
        glEnableVertexAttribArray((GLuint)x.main_uv);
        glVertexAttribPointer((GLuint)x.main_pos, 2, GL_FLOAT, GL_FALSE, sizeof(QuadVertex), &q[0].x);
        glVertexAttribPointer((GLuint)x.main_uv, 2, GL_FLOAT, GL_FALSE, sizeof(QuadVertex), &q[0].u);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        glDisableVertexAttribArray((GLuint)x.main_pos);
        glDisableVertexAttribArray((GLuint)x.main_uv);
    }

    if (show_fps) {
        char text[24];
        std::snprintf(text, sizeof(text), "%d fps", fps);
        const int len = (int)std::strlen(text);
        const int scale = 2;
        const int tw = std::max(len, 1) * 8 * scale;
        const int th = 8 * scale;
        x.overlay_px.assign((size_t)tw * th * 4, 0);
        for (int i = 0; i < len; i++) {
            unsigned char c = (unsigned char)text[i];
            if (c < 32 || c > 126) c = '?';
            for (int gy = 0; gy < 8; gy++) {
                const unsigned char bits = kFont8x8[c][gy];
                if (!bits) continue;
                for (int gx = 0; gx < 8; gx++) {
                    if (!(bits & (1u << gx))) continue;
                    for (int sy = 0; sy < scale; sy++) {
                        const int py = gy * scale + sy;
                        for (int sx = 0; sx < scale; sx++) {
                            const int px = i * 8 * scale + gx * scale + sx;
                            u8* p = &x.overlay_px[((size_t)py * tw + px) * 4];
                            p[0] = p[1] = p[2] = 255;
                            p[3] = 255;
                        }
                    }
                }
            }
        }
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, x.overlay_texture);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        if (tw != x.overlay_w || th != x.overlay_h) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, tw, th, 0, GL_RGBA, GL_UNSIGNED_BYTE, x.overlay_px.data());
            x.overlay_w = tw;
            x.overlay_h = th;
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, tw, th, GL_RGBA, GL_UNSIGNED_BYTE, x.overlay_px.data());
        }
        QuadVertex q[6];
        build_quad(q, 8.0f, 8.0f, (float)tw, (float)th, W, H);
        glUseProgram(x.overlay_prog);
        glUniform1i(x.overlay_tex, 0);
        glUniform4f(x.overlay_color, 110.0f / 255.0f, 220.0f / 255.0f, 140.0f / 255.0f, 1.0f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnableVertexAttribArray((GLuint)x.overlay_pos);
        glEnableVertexAttribArray((GLuint)x.overlay_uv);
        glVertexAttribPointer((GLuint)x.overlay_pos, 2, GL_FLOAT, GL_FALSE, sizeof(QuadVertex), &q[0].x);
        glVertexAttribPointer((GLuint)x.overlay_uv, 2, GL_FLOAT, GL_FALSE, sizeof(QuadVertex), &q[0].u);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        glDisableVertexAttribArray((GLuint)x.overlay_pos);
        glDisableVertexAttribArray((GLuint)x.overlay_uv);
        glDisable(GL_BLEND);
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
    return eglSwapBuffers(x.display, x.surface) == EGL_TRUE;
}
