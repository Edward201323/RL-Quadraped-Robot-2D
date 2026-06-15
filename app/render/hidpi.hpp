#pragma once

// Switch an SFML window's OpenGL surface to the display's physical (Retina) pixel
// resolution.
//
// SFML 2.6 creates its GL surface at the window's point size (e.g. 1200x740), so on a
// HiDPI/Retina display the OS upscales the rendered image to the backing store and
// everything looks soft. On macOS this asks the GL view for a best-resolution surface
// so it renders at native pixels instead. Returns the backing scale factor (2.0 on a
// typical Retina display, 1.0 otherwise) — the caller stretches SFML's viewport by
// this factor so drawing covers the now-larger surface. No-op returning 1.0 on
// platforms where this isn't needed.
float enableHiDpiRendering(void* windowHandle);
