// OpenGL (WGL) presentation backend for the PC window.
#include "gl_renderer.h"

#include <GL/gl.h>

#include "../src/frontend.h"

#include <cstring>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

GlRenderer::~GlRenderer() { shutdown(); }

bool GlRenderer::init(HWND hwnd) {
    if (!hwnd) return false;
    hwnd_ = hwnd;
    error_.clear();
    if (!dc_) {
        dc_ = GetDC(hwnd_);
        if (!dc_) {
            error_ = "GetDC failed";
            return false;
        }
    }
    if (!pixel_format_set_) {
        PIXELFORMATDESCRIPTOR pfd = {};
        pfd.nSize = sizeof(pfd);
        pfd.nVersion = 1;
        pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        pfd.iPixelType = PFD_TYPE_RGBA;
        pfd.cColorBits = 32;
        pfd.cAlphaBits = 8;
        pfd.cDepthBits = 24;
        pfd.cStencilBits = 8;
        pfd.iLayerType = PFD_MAIN_PLANE;
        const int pf = ChoosePixelFormat(dc_, &pfd);
        if (!pf || !SetPixelFormat(dc_, pf, &pfd)) {
            error_ = "no suitable OpenGL pixel format";
            ReleaseDC(hwnd_, dc_);
            dc_ = nullptr;
            return false;
        }
        pixel_format_set_ = true;
    }
    if (!ctx_) {
        ctx_ = wglCreateContext(dc_);
        if (!ctx_) {
            error_ = "wglCreateContext failed";
            return false;
        }
    }
    if (!wglMakeCurrent(dc_, ctx_)) {
        error_ = "wglMakeCurrent failed";
        return false;
    }
    return true;
}

void GlRenderer::shutdown() {
    if (ctx_) {
        if (dc_) wglMakeCurrent(dc_, ctx_);
        if (tex_) {
            GLuint t = (GLuint)tex_;
            glDeleteTextures(1, &t);
        }
        tex_ = 0;
        tex_w_ = tex_h_ = 0;
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(ctx_);
        ctx_ = nullptr;
    }
    if (dc_) {
        ReleaseDC(hwnd_, dc_);
        dc_ = nullptr;
    }
    rgba_.clear();
}

bool GlRenderer::present(const u32* src, int sw, int sh, int aspect, int filter, int client_w, int client_h) {
    if (!ready() || client_w <= 0 || client_h <= 0) return false;
    if (!wglMakeCurrent(dc_, ctx_)) return false;

    glViewport(0, 0, client_w, client_h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);

    if (!tex_) {
        GLuint t = 0;
        glGenTextures(1, &t);
        tex_ = (unsigned)t;
        if (!tex_) return false;
    }
    glBindTexture(GL_TEXTURE_2D, (GLuint)tex_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    const GLint gl_filter = filter == frontend::kFilterNearest ? GL_NEAREST : GL_LINEAR;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, gl_filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, gl_filter);

    const bool has_picture = src && sw > 0 && sh > 0;
    if (has_picture) {
        const size_t n = (size_t)sw * (size_t)sh;
        rgba_.resize(n);
        // gs.out is 0x00RRGGBB; GL_RGBA expects bytes [R,G,B,A] (0xFF000000 | B<<16 | G<<8 | R).
        for (size_t i = 0; i < n; i++) {
            const u32 c = src[i];
            rgba_[i] = 0xFF000000u | ((c & 0x0000FFu) << 16) | (c & 0x00FF00u) | ((c >> 16) & 0x0000FFu);
        }
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        if (sw != tex_w_ || sh != tex_h_) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, sw, sh, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba_.data());
            tex_w_ = sw;
            tex_h_ = sh;
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, sw, sh, GL_RGBA, GL_UNSIGNED_BYTE, rgba_.data());
        }
    }

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    if (has_picture) {
        const frontend::Rect r = frontend::fit_picture(client_w, client_h, aspect);
        // GL's origin is bottom-left; fit_picture returns top-left window coordinates.
        glViewport(r.x, client_h - (r.y + r.h), r.w, r.h);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0.0, 1.0, 0.0, 1.0, -1.0, 1.0);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
        glBegin(GL_QUADS);
        // Row 0 of the source is the top row, so it maps to the top edge (v = 0).
        glTexCoord2f(0.0f, 0.0f); glVertex2f(0.0f, 1.0f);
        glTexCoord2f(1.0f, 0.0f); glVertex2f(1.0f, 1.0f);
        glTexCoord2f(1.0f, 1.0f); glVertex2f(1.0f, 0.0f);
        glTexCoord2f(0.0f, 1.0f); glVertex2f(0.0f, 0.0f);
        glEnd();
        glDisable(GL_TEXTURE_2D);
    } else {
        glViewport(0, 0, client_w, client_h);
    }

    return SwapBuffers(dc_) != FALSE;
}
