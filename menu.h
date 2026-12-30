#pragma once
#include "raylib.h"
#include <vector>
#include <string>
enum Action { NONE, PLAY, CAR, TRACK, CLOUDS, EFFECTS, HDRI, MAINMENU, QUIT, SETTINGS, GRAPHICS, CONTROLS, BACK, WING, SETUP };
struct Menu {
    enum Page { MAIN, PAUSE, SETTINGSPAGE, GRAPHICSPAGE };
    Page page = MAIN; int sel = 0; bool controls = false;
    void open(Page p) { page = p; sel = 0; controls = false; }
    // Steps out of a submenu; returns false on the main and pause pages.
    bool back() {
        if (page == GRAPHICSPAGE) { open(SETTINGSPAGE); return true; }
        if (page == SETTINGSPAGE) { open(MAIN); return true; }
        return false;
    }
    Action draw(const char* car, const char* track, bool clouds, bool effects, const char* hdri) {
        struct Item { const char* label; std::string value; Action act; };
        std::vector<Item> items;
        if (page == MAIN) items = {{"Drive","",PLAY}, {"Car",car,CAR}, {"Wing design","",WING}, {"Car setup","",SETUP}, {"Track",track,TRACK}, {"Settings","",SETTINGS}, {"Quit","",QUIT}};
        else if (page == PAUSE) items = {{"Resume","",PLAY}, {"Main menu","",MAINMENU}, {"Quit","",QUIT}};
        else if (page == SETTINGSPAGE) items = {{"Graphics","",GRAPHICS}, {"Controls","",CONTROLS}, {"Back","",BACK}};
        else items = {{"Clouds", clouds ? "On (seen with HDRI off)" : "Off", CLOUDS}, {"Effects", effects ? "On" : "Off", EFFECTS},
                      {"HDRI sky", hdri, HDRI}, {"Back","",BACK}};
        const char* title[] = {"SIMULATOR", "PAUSED", "SETTINGS", "GRAPHICS"};
        float s = GetScreenHeight()/720.0f;
        int w = (int)(380*s), h = GetScreenHeight(), n = (int)items.size();
        const Color orange = {255, 122, 0, 255};
        DrawRectangle(0, 0, w, h, Fade(BLACK, 0.78f));
        DrawRectangleGradientH(w, 0, (int)(120*s), h, Fade(BLACK, 0.78f), BLANK);
        DrawRectangle((int)(36*s), (int)(48*s), (int)(8*s), (int)(64*s), orange);
        DrawText("F1 2026", (int)(56*s), (int)(48*s), (int)(48*s), WHITE);
        DrawText(title[page], (int)(58*s), (int)(96*s), (int)(18*s), GRAY);
        auto pad = [](int b) { return IsGamepadAvailable(0) && IsGamepadButtonPressed(0, b); };
        if (IsKeyPressed(KEY_DOWN) || IsKeyPressed(KEY_S) || pad(GAMEPAD_BUTTON_LEFT_FACE_DOWN)) sel = (sel+1)%n;
        if (IsKeyPressed(KEY_UP) || IsKeyPressed(KEY_W) || pad(GAMEPAD_BUTTON_LEFT_FACE_UP)) sel = (sel+n-1)%n;
        Vector2 md = GetMouseDelta(); bool click = false;
        for (int i = 0; i < n; i++) {
            Rectangle r = {0, (150 + i*76)*s, (float)w, 68*s};
            if (CheckCollisionPointRec(GetMousePosition(), r)) {
                if (md.x != 0 || md.y != 0) sel = i;
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { sel = i; click = true; }
            }
            bool on = sel == i, has = !items[i].value.empty();
            if (on) { DrawRectangleRec(r, Fade(orange, 0.22f)); DrawRectangle(0, (int)r.y, (int)(6*s), (int)r.height, orange); }
            float ty = r.y + (has ? 10 : 20)*s;
            DrawText(items[i].label, (int)(40*s), (int)ty, (int)(30*s), on ? WHITE : LIGHTGRAY);
            if (has) DrawText(items[i].value.c_str(), (int)(40*s), (int)(ty + 34*s), (int)(18*s), on ? orange : GRAY);
        }
        DrawText("Arrows + Enter or mouse", (int)(40*s), h - (int)(36*s), (int)(16*s), GRAY);
        if (controls) {
            DrawRectangleRec({w + 40*s, 170*s, 460*s, 420*s}, Fade(BLACK, 0.8f));
            DrawText("W / S    throttle / brake\nA / D    steer\nX    straight-line aero\nT    driving assist\n"
                     "G    reverse\nQ / E    gears\nF    auto/manual\nB    battery mode\nR    reset to track\nC    camera\nM    track\nEsc    pause / back",
                     (int)(w + 64*s), (int)(190*s), (int)(20*s), WHITE);
        }
        bool enter = click || IsKeyPressed(KEY_ENTER) || pad(GAMEPAD_BUTTON_RIGHT_FACE_DOWN);
        Action a = enter ? items[sel].act : NONE;
        if (pad(GAMEPAD_BUTTON_RIGHT_FACE_RIGHT)) a = BACK;
        if (a == SETTINGS) open(SETTINGSPAGE);
        else if (a == GRAPHICS) open(GRAPHICSPAGE);
        else if (a == CONTROLS) controls = !controls;
        else if (a == BACK) back();
        else return a;
        return NONE;
    }
};
