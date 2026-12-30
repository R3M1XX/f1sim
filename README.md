# F1 2026 (single player)
1. Copy the four .glb files into a `models/` folder here (keep their names).
2. `cmake -B build && cmake --build build --config Release` (needs CMake, Git and a C++17 compiler; raylib is downloaded automatically).
3. Run from this folder: `./build/f1game` (Windows: `build\Release\f1game.exe`).

Linux also needs the X11 and OpenGL development packages. Gamepad triggers and left stick work too.
New tracks: add an entry to `makeTracks()` in tracks.h (control points as x, y, height; lap length; width).
