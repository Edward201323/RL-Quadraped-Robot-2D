#import <Cocoa/Cocoa.h>

#include "render/hidpi.hpp"

// This shim deliberately uses the legacy NSOpenGL* API: SFML 2.6 renders with OpenGL,
// so this is the surface it actually owns. Apple deprecated these in 10.14 in favour
// of Metal, but they remain functional through current macOS — silence that noise.
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"

namespace {
// SFML's OpenGL view lives somewhere under the window's content view; flip the flag
// on the whole subtree so we don't depend on the exact view nesting.
void enableBestResolution(NSView* view) {
    if (!view) return;
    [view setWantsBestResolutionOpenGLSurface:YES];
    for (NSView* sub in [view subviews]) enableBestResolution(sub);
}
}  // namespace

float enableHiDpiRendering(void* windowHandle) {
    NSWindow* window = (NSWindow*)windowHandle;
    if (!window) return 1.f;
    enableBestResolution([window contentView]);
    // The GL context's drawable was sized before we flipped the flag, so force it to
    // re-fit the now-larger backing store. Without this the surface stays at point
    // size and our enlarged viewport just clips.
    NSOpenGLContext* ctx = [NSOpenGLContext currentContext];
    if (ctx) [ctx update];
    return static_cast<float>([window backingScaleFactor]);
}

#pragma clang diagnostic pop
