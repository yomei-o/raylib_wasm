// raylib WASM デモ: 跳ねるボール + 回転する 3D キューブ
// WebGL (GLES2) / ソフトウェアレンダラ (rlsw → Canvas2D) のどちらでもビルドできる
#include "raylib.h"
#include "rlgl.h"
#include <math.h>
#include <stdio.h>
#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#endif

#define SCREEN_W 800
#define SCREEN_H 450
#define MAX_BALLS 400

typedef struct { Vector2 pos, vel; float r; Color col; } Ball;

static Ball balls[MAX_BALLS];
static int ballCount = 0;
static Camera3D cam;
static float angle = 0.0f;

static void AddBall(Vector2 p)
{
    if (ballCount >= MAX_BALLS) return;
    Ball *b = &balls[ballCount++];
    b->pos = p;
    b->vel = (Vector2){ (float)GetRandomValue(-300, 300), (float)GetRandomValue(-400, -100) };
    b->r = (float)GetRandomValue(6, 18);
    b->col = ColorFromHSV((float)GetRandomValue(0, 360), 0.75f, 0.95f);
}

static const char *RendererName(void)
{
    switch (rlGetVersion()) {
        case RL_OPENGL_SOFTWARE: return "Software (rlsw -> Canvas2D)";
        case RL_OPENGL_ES_20:    return "WebGL 1.0 (GLES2)";
        case RL_OPENGL_ES_30:    return "WebGL 2.0 (GLES3)";
        default:                 return "OpenGL";
    }
}

static void UpdateDrawFrame(void)
{
    float dt = GetFrameTime();
    if (dt > 0.05f) dt = 0.05f;

    // 入力: クリック/タッチ押しっぱなしでボール追加、スペース or 右クリックでリセット
    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) { AddBall(GetMousePosition()); AddBall(GetMousePosition()); }
    if (IsKeyPressed(KEY_SPACE) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) ballCount = 0;

    for (int i = 0; i < ballCount; i++) {
        Ball *b = &balls[i];
        b->vel.y += 900.0f*dt;
        b->pos.x += b->vel.x*dt;
        b->pos.y += b->vel.y*dt;
        if (b->pos.x < b->r)            { b->pos.x = b->r;            b->vel.x = -b->vel.x*0.9f; }
        if (b->pos.x > SCREEN_W - b->r) { b->pos.x = SCREEN_W - b->r; b->vel.x = -b->vel.x*0.9f; }
        if (b->pos.y > SCREEN_H - b->r) { b->pos.y = SCREEN_H - b->r; b->vel.y = -b->vel.y*0.85f; b->vel.x *= 0.99f; }
    }
    angle += 60.0f*dt;

    BeginDrawing();
    ClearBackground((Color){ 18, 20, 32, 255 });

    // 背景グリッド
    for (int x = 0; x < SCREEN_W; x += 40) DrawLine(x, 0, x, SCREEN_H, (Color){ 40, 44, 66, 255 });
    for (int y = 0; y < SCREEN_H; y += 40) DrawLine(0, y, SCREEN_W, y, (Color){ 40, 44, 66, 255 });

    // 3D: 回転キューブ
    BeginMode3D(cam);
        rlPushMatrix();
        rlRotatef(angle, 0.3f, 1.0f, 0.2f);
        DrawCube((Vector3){ 0, 0, 0 }, 2.0f, 2.0f, 2.0f, (Color){ 230, 80, 90, 255 });
        DrawCubeWires((Vector3){ 0, 0, 0 }, 2.02f, 2.02f, 2.02f, RAYWHITE);
        rlPopMatrix();
        DrawGrid(10, 1.0f);
    EndMode3D();

    // 2D: ボール
    for (int i = 0; i < ballCount; i++) DrawCircleV(balls[i].pos, balls[i].r, balls[i].col);

    // HUD
    DrawRectangle(8, 8, 330, 78, Fade(BLACK, 0.55f));
    DrawText(TextFormat("Renderer: %s", RendererName()), 16, 14, 16, RAYWHITE);
    DrawText(TextFormat("FPS: %d   Balls: %d", GetFPS(), ballCount), 16, 36, 16, LIME);
    DrawText("Click/touch: add balls  Space/RClick: reset", 16, 58, 14, LIGHTGRAY);

    EndDrawing();
}

int main(void)
{
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(SCREEN_W, SCREEN_H, "raylib wasm demo");

    cam.position = (Vector3){ 6.0f, 4.0f, 6.0f };
    cam.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    cam.up = (Vector3){ 0.0f, 1.0f, 0.0f };
    cam.fovy = 45.0f;
    cam.projection = CAMERA_PERSPECTIVE;

    for (int i = 0; i < 30; i++) AddBall((Vector2){ (float)GetRandomValue(50, SCREEN_W - 50), (float)GetRandomValue(50, 200) });

#ifdef __EMSCRIPTEN__
    emscripten_set_main_loop(UpdateDrawFrame, 0, 1);
#else
    SetTargetFPS(60);
    while (!WindowShouldClose()) UpdateDrawFrame();
#endif
    CloseWindow();
    return 0;
}
