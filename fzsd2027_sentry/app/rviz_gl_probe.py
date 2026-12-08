#!/usr/bin/env python3
"""Report the active desktop compatibility GL context without opening a window."""
import ctypes

from PyQt5.QtGui import QGuiApplication, QOffscreenSurface, QOpenGLContext, QSurfaceFormat


def main():
    app = QGuiApplication([])
    requested = QSurfaceFormat()
    requested.setVersion(3, 0)
    requested.setProfile(QSurfaceFormat.CompatibilityProfile)
    surface = QOffscreenSurface()
    surface.setFormat(requested)
    surface.create()
    context = QOpenGLContext()
    context.setFormat(requested)
    if not context.create() or not context.makeCurrent(surface):
        raise SystemExit('Cannot create the desktop OpenGL compatibility context')
    gl = ctypes.CDLL('libGL.so.1')
    gl.glGetString.argtypes = [ctypes.c_uint]
    gl.glGetString.restype = ctypes.c_char_p
    for label, code in [('renderer', 0x1F01), ('version', 0x1F02),
                        ('shading language version', 0x8B8C)]:
        value = gl.glGetString(code)
        print(f'OpenGL {label} string: '+(value.decode() if value else 'unknown'))
    print(' '.join(sorted(bytes(extension).decode() for extension in context.extensions())))
    context.doneCurrent()
    surface.destroy()
    app.quit()


if __name__ == '__main__':
    main()
