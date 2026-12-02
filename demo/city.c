// 自動運転の街デモ (raylib / WebGL・ソフトウェア描画どちらでも動作)
// - Kenney City Kit (CC0) の道路・建物・車モデルを読み込んで碁盤目の街を作る
// - 左側通行・信号サイクル・追従走行(IDM)・黄信号判断・右折待ち・交差点内停止禁止
// - 自車(ego) の予定経路・周辺車両の検知枠・距離ラベル・次の信号を表示
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define EXPORT EMSCRIPTEN_KEEPALIVE
// URL の ?cam=0..2&cars=N&seed=N を読む
EM_JS(int, QueryParam, (int which, int def), {
    const k = ['cam', 'cars', 'seed', 'dbg', 'w', 'lod', 'peds', 'fcam', 'fov'][which];
    if (typeof location === 'undefined') return def;
    const v = new URLSearchParams(location.search).get(k);
    return v === null ? def : (parseInt(v) | 0);
});
#else
#define EXPORT
static int QueryParam(int which, int def) { static const char *names[] = { "CAM", "CARS", "SEED", "DBG", "W", "LOD", "PEDS", "FCAM", "FOV" };
    const char *e = getenv(names[which]); return e ? atoi(e) : def; }
#endif

//----------------------------------------------------------------------------------
// 定数（長さの単位はタイル。1 タイル ≒ 8.75m、1 車線 = 0.4 タイル ≒ 3.5m）
//----------------------------------------------------------------------------------
#define GRID       5                        // 交差点の数（一辺）
#define BLOCK      4                        // 交差点の間隔（タイル）
#define MAP        (BLOCK*(GRID - 1) + 1)   // 17 x 17 タイル
#define NODES      (GRID*GRID)
#define LANES      (NODES*4)
#define LANE_OFF   0.2f                     // 車線中心のずれ（道路中心から左へ）
#define LANE_LEN   (BLOCK - 1.0f)           // 交差点タイルの端から次の交差点タイルの端まで
#define CAR_SCALE  0.2f
#define MAX_CARS   96
#define TILE_M     8.75f
#define TURN_SAMPLES 16
#define ROUTE_N    4
#define CYCLE      22.0f                    // 信号サイクル（秒）

enum { DIR_E, DIR_S, DIR_W, DIR_N };        // +X, +Z, -X, -Z
static const Vector3 DIRV[4] = { { 1, 0, 0 }, { 0, 0, 1 }, { -1, 0, 0 }, { 0, 0, -1 } };
static Vector3 LeftOf(int d) { return (Vector3){ DIRV[d].z, 0, -DIRV[d].x }; }   // 進行方向の左
static int RightDir(int d) { return (d + 1) & 3; }
static int LeftDir(int d) { return (d + 3) & 3; }
static int Opp(int d) { return (d + 2) & 3; }

enum { SIG_GREEN, SIG_YELLOW, SIG_RED };
enum { ST_CRUISE, ST_FOLLOW, ST_RED, ST_YELLOW_STOP, ST_YIELD, ST_YIELD_PED, ST_BLOCKED, ST_TURN };
static const char *STATE_NAME[] = { "CRUISE", "FOLLOW", "STOP (RED)", "STOP (YELLOW)", "YIELD (RIGHT TURN)", "YIELD (PEDESTRIAN)", "WAIT (BOX BLOCKED)", "TURNING" };

//----------------------------------------------------------------------------------
// モデル
//----------------------------------------------------------------------------------
enum { RM_STRAIGHT, RM_CROSS, RM_T, RM_BEND, RM_TILE, RM_LIGHT, RM_COUNT };
static const char *ROAD_FILES[RM_COUNT] = { "road-straight", "road-crossroad-path", "road-intersection-path", "road-bend", "tile-low", "light-square" };
static const char *COMM_FILES[] = { "building-a", "building-b", "building-c", "building-d", "building-e", "building-f", "building-g", "building-h", "building-i", "building-l", "building-m" };
static const char *SKY_FILES[] = { "building-skyscraper-a", "building-skyscraper-b", "building-skyscraper-c", "building-skyscraper-d", "building-skyscraper-e" };
static const char *SUB_FILES[] = { "building-type-a", "building-type-b", "building-type-c", "building-type-d", "building-type-e", "building-type-f", "building-type-h", "building-type-i", "building-type-j", "building-type-k", "building-type-l", "building-type-o", "building-type-p", "building-type-r", "building-type-s", "building-type-u" };
static const char *TREE_FILES[] = { "tree-large", "tree-small", "planter" };
static const char *PED_FILES[] = { "character-male-a", "character-male-b", "character-male-c", "character-male-d", "character-male-e", "character-male-f",
                                   "character-female-a", "character-female-b", "character-female-c", "character-female-d", "character-female-e", "character-female-f" };
static const char *CAR_FILES[] = { "sedan", "taxi", "suv", "van", "hatchback-sports", "sedan-sports", "delivery", "truck", "police", "ambulance", "garbage-truck", "suv-luxury" };
#define NCOMM ((int)(sizeof(COMM_FILES)/sizeof(*COMM_FILES)))
#define NSKY  ((int)(sizeof(SKY_FILES)/sizeof(*SKY_FILES)))
#define NSUB  ((int)(sizeof(SUB_FILES)/sizeof(*SUB_FILES)))
#define NTREE ((int)(sizeof(TREE_FILES)/sizeof(*TREE_FILES)))
#define NCARM ((int)(sizeof(CAR_FILES)/sizeof(*CAR_FILES)))
#define EGO_MODEL (NCARM - 1)
#define NPEDM ((int)(sizeof(PED_FILES)/sizeof(*PED_FILES)))

static Model roadM[RM_COUNT], commM[NCOMM], skyM[NSKY], subM[NSUB], treeM[NTREE], carM[NCARM];
static float carLen[NCARM];
static Model pedM[NPEDM];
static ModelAnimation *pedAnims = NULL;
static int pedAnimCount = 0, pedWalkAnim = -1, pedIdleAnim = -1;

// 車の簡易モデル（遠景用）: 車体メッシュ + 8 角柱のタイヤ（元のタイヤは 1 本 332 三角形あって重い）
typedef struct { int body; int wheelCount; BoundingBox wheel[4]; } CarLod;
static CarLod carLod[NCARM];
static Mesh wheelMesh;
static Material wheelMat;

// 箱 LOD 用: モデルの外接箱と、壁（垂直面）・屋根（上向き面）のテクスチャ平均色
typedef struct { BoundingBox bb; Color wall, roof; bool flat; } BoxInfo;
static BoxInfo subBox[NSUB], commBox[NCOMM], skyBox[NSKY], carBox[NCARM], pedBox[NPEDM];

typedef struct { Model *m; const BoxInfo *box; Vector3 pos, center; float rot, scale, radius; } Inst;
static Inst inst[2048];
static int instCount = 0;

// LOD を使う距離（ソフトウェア描画では三角形数が速度を決めるので近めから簡易モデル）
static float lodDistBuilding = 1e9f, lodDistCar = 1e9f, lodDistHouse = 1e9f, lodDistCarBox = 1e9f, lodDistPed = 1e9f;

//----------------------------------------------------------------------------------
// 視錐台カリング
//----------------------------------------------------------------------------------
static Vector3 cullPos, cullFwd, cullRight, cullUp;
static float cullTanH, cullTanV, cullKH, cullKV;

static void PrepareCull(Camera3D c, float aspect)
{
    cullPos = c.position;
    cullFwd = Vector3Normalize(Vector3Subtract(c.target, c.position));
    cullRight = Vector3Normalize(Vector3CrossProduct(cullFwd, c.up));
    cullUp = Vector3CrossProduct(cullRight, cullFwd);
    cullTanV = tanf(c.fovy*0.5f*DEG2RAD);
    cullTanH = cullTanV*aspect;
    cullKH = sqrtf(1 + cullTanH*cullTanH); cullKV = sqrtf(1 + cullTanV*cullTanV);
}
// 見えるなら視点からの距離、見えないなら -1
static float CullSphere(Vector3 c, float r)
{
    Vector3 v = Vector3Subtract(c, cullPos);
    float z = Vector3DotProduct(v, cullFwd);
    if (z < -r) return -1;
    if (fabsf(Vector3DotProduct(v, cullRight)) > z*cullTanH + r*cullKH) return -1;
    if (fabsf(Vector3DotProduct(v, cullUp)) > z*cullTanV + r*cullKV) return -1;
    return Vector3Length(v);
}

// モデルの三角形を走査して、面積で重み付けした壁色・屋根色を求める
static BoxInfo AnalyzeModel(const Model *m, Image tex)
{
    BoxInfo bi = { GetModelBoundingBox(*m), WHITE, GRAY, false };
    double acc[2][4] = { { 0 } };
    for (int k = 0; k < m->meshCount; k++) {
        const Mesh *me = &m->meshes[k];
        if (!me->vertices || !me->texcoords) continue;
        for (int t = 0; t < me->triangleCount; t++) {
            int id[3];
            for (int c = 0; c < 3; c++) id[c] = me->indices ? me->indices[t*3 + c] : t*3 + c;
            Vector3 v[3];
            float u = 0, w = 0;
            for (int c = 0; c < 3; c++) {
                v[c] = (Vector3){ me->vertices[id[c]*3], me->vertices[id[c]*3 + 1], me->vertices[id[c]*3 + 2] };
                u += me->texcoords[id[c]*2]/3; w += me->texcoords[id[c]*2 + 1]/3;
            }
            Vector3 n = Vector3CrossProduct(Vector3Subtract(v[1], v[0]), Vector3Subtract(v[2], v[0]));
            float area = Vector3Length(n)*0.5f;
            if (area <= 0) continue;
            float ny = n.y/(area*2);
            int slot = (ny > 0.5f) ? 1 : (fabsf(ny) < 0.3f ? 0 : -1);
            if (slot < 0) continue;
            int px = (int)((u - floorf(u))*tex.width), py = (int)((w - floorf(w))*tex.height);
            Color col = GetImageColor(tex, px, py);
            acc[slot][0] += col.r*area; acc[slot][1] += col.g*area; acc[slot][2] += col.b*area; acc[slot][3] += area;
        }
    }
    for (int sl = 0; sl < 2; sl++) if (acc[sl][3] > 0) {
        Color c = { (unsigned char)(acc[sl][0]/acc[sl][3]), (unsigned char)(acc[sl][1]/acc[sl][3]), (unsigned char)(acc[sl][2]/acc[sl][3]), 255 };
        if (sl == 0) bi.wall = c; else bi.roof = c;
    }
    return bi;
}

static Color Shade(Color c, float k) { return (Color){ (unsigned char)fminf(c.r*k, 255), (unsigned char)fminf(c.g*k, 255), (unsigned char)fminf(c.b*k, 255), c.a }; }

// 面ごとに明るさを変えた箱（簡易ライティング）。上面なし指定可
static void DrawShadedBox(Vector3 c, float sx, float sy, float sz, Color col, bool top)
{
    float x0 = c.x - sx*0.5f, x1 = c.x + sx*0.5f, y0 = c.y - sy*0.5f, y1 = c.y + sy*0.5f, z0 = c.z - sz*0.5f, z1 = c.z + sz*0.5f;
    rlBegin(RL_TRIANGLES);
    #define QUAD(cc, ax, ay, az, bx, by, bz, cx_, cy_, cz_, dx, dy, dz)         rlColor4ub(cc.r, cc.g, cc.b, cc.a);         rlVertex3f(ax, ay, az); rlVertex3f(bx, by, bz); rlVertex3f(cx_, cy_, cz_);         rlVertex3f(ax, ay, az); rlVertex3f(cx_, cy_, cz_); rlVertex3f(dx, dy, dz);
    Color cs = Shade(col, 0.95f), ce = Shade(col, 0.82f), cn = Shade(col, 0.70f), cw = Shade(col, 0.62f), ct = Shade(col, 1.08f);
    QUAD(cs, x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1)   // +Z
    QUAD(cn, x1, y0, z0, x0, y0, z0, x0, y1, z0, x1, y1, z0)   // -Z
    QUAD(ce, x1, y0, z1, x1, y0, z0, x1, y1, z0, x1, y1, z1)   // +X
    QUAD(cw, x0, y0, z0, x0, y0, z1, x0, y1, z1, x0, y1, z0)   // -X
    if (top) { QUAD(ct, x0, y1, z1, x1, y1, z1, x1, y1, z0, x0, y1, z0) }
    #undef QUAD
    rlEnd();
}

// 箱 LOD（家）: 壁の箱 + 切妻屋根
static void DrawHouseBox(const BoxInfo *b, Vector3 pos, float rot, float scale)
{
    rlPushMatrix();
    rlTranslatef(pos.x, pos.y, pos.z);
    rlRotatef(rot, 0, 1, 0);
    rlScalef(scale, scale, scale);
    Vector3 mn = b->bb.min, mx = b->bb.max;
    float cx = (mn.x + mx.x)*0.5f, cz = (mn.z + mx.z)*0.5f, sx = (mx.x - mn.x)*0.86f, sz = (mx.z - mn.z)*0.86f;
    if (b->flat) {
        // ビル: 壁の箱 + 屋上
        float h = mx.y - mn.y;
        DrawShadedBox((Vector3){ cx, h*0.5f, cz }, sx, h, sz, b->wall, false);
        DrawShadedBox((Vector3){ cx, h - 0.01f, cz }, sx, 0.02f, sz, b->roof, true);
        // 階ごとの窓の帯（側面だけ、上下は開いた箱）
        Color win = { (unsigned char)(b->wall.r*0.35f + 20), (unsigned char)(b->wall.g*0.4f + 35), (unsigned char)(b->wall.b*0.5f + 70), 255 };
        const float floorH = 0.3f;
        for (float y = 0.12f; y + floorH*0.5f < h - 0.05f; y += floorH)
            DrawShadedBox((Vector3){ cx, y + floorH*0.3f, cz }, sx + 0.012f, floorH*0.45f, sz + 0.012f, win, false);
        rlPopMatrix();
        return;
    }
    float h = mx.y - mn.y, wallH = h*0.58f;
    DrawShadedBox((Vector3){ cx, wallH*0.5f, cz }, sx, wallH, sz, b->wall, false);
    // 屋根: 長い辺に沿った三角柱
    float rx = sx*0.55f, rz = sz*0.55f, y0 = wallH, y1 = h;
    Color rc = b->roof, rs = { (unsigned char)(rc.r*0.8f), (unsigned char)(rc.g*0.8f), (unsigned char)(rc.b*0.8f), 255 };
    Vector3 a, bq, c, d, e, f;
    if (sx >= sz) {
        a = (Vector3){ cx - rx, y0, cz - rz }; bq = (Vector3){ cx + rx, y0, cz - rz };
        c = (Vector3){ cx + rx, y0, cz + rz }; d = (Vector3){ cx - rx, y0, cz + rz };
        e = (Vector3){ cx - rx, y1, cz }; f = (Vector3){ cx + rx, y1, cz };
        DrawTriangle3D(a, e, f, rs); DrawTriangle3D(a, f, bq, rs);      // 北面
        DrawTriangle3D(d, c, f, rc); DrawTriangle3D(d, f, e, rc);       // 南面
        DrawTriangle3D(a, d, e, b->wall); DrawTriangle3D(bq, f, c, b->wall);
    } else {
        a = (Vector3){ cx - rx, y0, cz - rz }; bq = (Vector3){ cx - rx, y0, cz + rz };
        c = (Vector3){ cx + rx, y0, cz + rz }; d = (Vector3){ cx + rx, y0, cz - rz };
        e = (Vector3){ cx, y1, cz - rz }; f = (Vector3){ cx, y1, cz + rz };
        DrawTriangle3D(a, bq, f, rs); DrawTriangle3D(a, f, e, rs);
        DrawTriangle3D(d, e, f, rc); DrawTriangle3D(d, f, c, rc);
        DrawTriangle3D(a, e, d, b->wall); DrawTriangle3D(bq, c, f, b->wall);
    }
    rlPopMatrix();
}

//----------------------------------------------------------------------------------
// 道路ネットワーク
//----------------------------------------------------------------------------------
static bool hasDir[NODES][4];
static int degree[NODES];
static float sigOffset[NODES];
static Vector3 turnPts[NODES][4][4][TURN_SAMPLES + 1];
static float turnCum[NODES][4][4][TURN_SAMPLES + 1];

static Vector3 NodePos(int n) { return (Vector3){ (float)((n%GRID)*BLOCK), 0, (float)((n/GRID)*BLOCK) }; }
static int Neighbor(int n, int d)
{
    int x = n%GRID + (int)DIRV[d].x, y = n/GRID + (int)DIRV[d].z;
    return (x < 0 || y < 0 || x >= GRID || y >= GRID) ? -1 : y*GRID + x;
}
static int LaneTo(int lane) { return Neighbor(lane/4, lane%4); }
static Vector3 LanePoint(int lane, float s)
{
    int d = lane%4;
    Vector3 p = Vector3Add(NodePos(lane/4), Vector3Scale(DIRV[d], 0.5f + s));
    return Vector3Add(p, Vector3Scale(LeftOf(d), LANE_OFF));
}
static float TurnLen(int m, int din, int dout) { return turnCum[m][din][dout][TURN_SAMPLES]; }
static Vector3 TurnPoint(int m, int din, int dout, float s, Vector3 *tangent)
{
    const float *cum = turnCum[m][din][dout];
    const Vector3 *pts = turnPts[m][din][dout];
    int i = 0;
    while (i < TURN_SAMPLES - 1 && cum[i + 1] < s) i++;
    float seg = cum[i + 1] - cum[i];
    float t = seg > 0 ? Clamp((s - cum[i])/seg, 0, 1) : 0;
    if (tangent) *tangent = Vector3Normalize(Vector3Subtract(pts[i + 1], pts[i]));
    return Vector3Lerp(pts[i], pts[i + 1], t);
}

static float simTime = 0;     // シミュレーション時刻（一時停止中は進まない）

static int SignalState(int m, int din)
{
    if (degree[m] < 3) return SIG_GREEN;    // 角（カーブ）は信号なし
    float t = fmodf(simTime + sigOffset[m], CYCLE);
    bool ew = (din == DIR_E || din == DIR_W);
    float ph = ew ? t : fmodf(t + CYCLE*0.5f, CYCLE);   // 東西→南北の順
    if (ph < 8.0f) return SIG_GREEN;
    if (ph < 10.0f) return SIG_YELLOW;
    return SIG_RED;
}

static unsigned int rngState = 12345;
static unsigned int Rnd(void) { rngState = rngState*1664525u + 1013904223u; return rngState >> 8; }
static float Rndf(void) { return (Rnd() & 0xFFFF)/65535.0f; }

static void BuildNetwork(void)
{
    for (int n = 0; n < NODES; n++) {
        degree[n] = 0;
        for (int d = 0; d < 4; d++) { hasDir[n][d] = Neighbor(n, d) >= 0; degree[n] += hasDir[n][d]; }
        sigOffset[n] = (float)((n%GRID) + (n/GRID))*2.5f;
        for (int din = 0; din < 4; din++) for (int dout = 0; dout < 4; dout++) {
            if (!hasDir[n][Opp(din)] || !hasDir[n][dout] || dout == Opp(din)) continue;
            Vector3 p0 = LanePoint(Neighbor(n, Opp(din))*4 + din, LANE_LEN);
            Vector3 p3 = LanePoint(n*4 + dout, 0);
            float k = (din == dout) ? 0.33f : 0.55f*Vector3Distance(p0, p3)/1.41421f;
            Vector3 p1 = Vector3Add(p0, Vector3Scale(DIRV[din], k));
            Vector3 p2 = Vector3Subtract(p3, Vector3Scale(DIRV[dout], k));
            float cum = 0;
            for (int i = 0; i <= TURN_SAMPLES; i++) {
                float t = (float)i/TURN_SAMPLES, u = 1 - t;
                Vector3 p = Vector3Add(Vector3Add(Vector3Scale(p0, u*u*u), Vector3Scale(p1, 3*u*u*t)),
                                       Vector3Add(Vector3Scale(p2, 3*u*t*t), Vector3Scale(p3, t*t*t)));
                if (i > 0) cum += Vector3Distance(p, turnPts[n][din][dout][i - 1]);
                turnPts[n][din][dout][i] = p;
                turnCum[n][din][dout][i] = cum;
            }
        }
    }
}

//----------------------------------------------------------------------------------
// 静的な街（道路タイル・建物・街灯）
//----------------------------------------------------------------------------------
// box: 遠景で箱 LOD に置き換える情報（NULL なら常にモデルを描く）
static void AddInstBox(Model *m, const BoxInfo *box, float x, float z, float rot, float scale)
{
    if (instCount >= (int)(sizeof(inst)/sizeof(*inst))) return;
    BoundingBox bb = GetModelBoundingBox(*m);
    Vector3 c = Vector3Scale(Vector3Add(bb.min, bb.max), 0.5f*scale);
    float r = Vector3Distance(bb.min, bb.max)*0.5f*scale + sqrtf(c.x*c.x + c.z*c.z);
    inst[instCount++] = (Inst){ m, box, { x, 0, z }, { x, c.y, z }, rot, scale, r };
}
static void AddInst(Model *m, float x, float z, float rot, float scale) { AddInstBox(m, NULL, x, z, rot, scale); }

// 既定の向きで開いている方向 defMask を actualMask に合わせる回転（90°単位）
// Y 軸まわり +90° 回転で方向 d は (d+3)%4 に移る
static float FitRotation(int defMask, int actualMask)
{
    for (int k = 0; k < 4; k++) {
        int m = 0;
        for (int d = 0; d < 4; d++) if (defMask & (1 << d)) m |= 1 << ((d - k + 4) & 3);
        if (m == actualMask) return 90.0f*k;
    }
    return 0;
}
static float FaceRotation(int d) { return atan2f(DIRV[d].x, DIRV[d].z)*RAD2DEG; }   // モデルの +Z を d に向ける

static void BuildCity(void)
{
    for (int j = 0; j < MAP; j++) for (int i = 0; i < MAP; i++) {
        bool col = (i%BLOCK == 0), row = (j%BLOCK == 0);
        if (col && row) {
            int n = (j/BLOCK)*GRID + i/BLOCK, mask = 0;
            for (int d = 0; d < 4; d++) if (hasDir[n][d]) mask |= 1 << d;
            if (degree[n] == 4) AddInst(&roadM[RM_CROSS], i, j, 0, 1);
            else if (degree[n] == 3) AddInst(&roadM[RM_T], i, j, FitRotation((1 << DIR_E) | (1 << DIR_W) | (1 << DIR_S), mask), 1);
            else AddInst(&roadM[RM_BEND], i, j, FitRotation((1 << DIR_S) | (1 << DIR_W), mask), 1);
        } else if (row) {
            AddInst(&roadM[RM_STRAIGHT], i, j, 0, 1);
            if (i%BLOCK == 2) { AddInst(&roadM[RM_LIGHT], i, j + 0.45f, 0, 1); AddInst(&roadM[RM_LIGHT], i, j - 0.45f, 180, 1); }
        } else if (col) {
            AddInst(&roadM[RM_STRAIGHT], i, j, 90, 1);
            if (j%BLOCK == 2) { AddInst(&roadM[RM_LIGHT], i + 0.45f, j, 90, 1); AddInst(&roadM[RM_LIGHT], i - 0.45f, j, 270, 1); }
        } else {
            int bx = i/BLOCK, by = j/BLOCK, li = i%BLOCK, lj = j%BLOCK;
            bool downtown = (bx >= 1 && bx <= 2 && by >= 1 && by <= 2);
            // 道路に面する向き
            int face = -1;
            if (lj == 1) face = DIR_N; else if (lj == 3) face = DIR_S;
            if (li == 1 && (face < 0 || Rnd()%2)) face = DIR_W; else if (li == 3 && (face < 0 || Rnd()%2)) face = DIR_E;
            if (downtown) {
                AddInst(&roadM[RM_TILE], i, j, 0, 1);
                if (face < 0) AddInst(&treeM[2], i, j, 0, 1.5f);
                else if (Rnd()%3 == 0) { int k = Rnd()%NSKY; AddInstBox(&skyM[k], &skyBox[k], i, j, FaceRotation(face), 0.7f); }
                else { int k = Rnd()%NCOMM; AddInstBox(&commM[k], &commBox[k], i, j, FaceRotation(face), 0.9f); }
            } else {
                // 住宅地: 家は 6 割程度、残りは庭木
                if (face < 0 || Rnd()%5 < 2) {
                    AddInst(&treeM[0], i - 0.2f, j - 0.15f, 0, 1.3f);
                    AddInst(&treeM[1], i + 0.25f, j + 0.2f, 0, 1.3f);
                    if (face >= 0) AddInst(&treeM[Rnd()%2], i + 0.2f, j - 0.25f, 0, 1.1f);
                }
                else { int k = Rnd()%NSUB; AddInstBox(&subM[k], &subBox[k], i, j, FaceRotation(face), 0.62f); }
            }
        }
    }
}

// 信号機（手続き的に描画）: 交差点の向こう側・左の角に柱、車線の上に横型の灯器（左から 青・黄・赤）
static void DrawSignals(int highlightNode, int highlightDir)
{
    for (int n = 0; n < NODES; n++) {
        if (degree[n] < 3) continue;
        Vector3 c = NodePos(n);
        for (int din = 0; din < 4; din++) {
            if (!hasDir[n][Opp(din)]) continue;
            Vector3 f = DIRV[din], l = LeftOf(din);
            Vector3 corner = Vector3Add(c, Vector3Add(Vector3Scale(f, 0.46f), Vector3Scale(l, 0.46f)));
            const float h = 0.55f;
            DrawCube((Vector3){ corner.x, h*0.5f, corner.z }, 0.03f, h, 0.03f, (Color){ 120, 124, 130, 255 });
            Vector3 head = Vector3Add(c, Vector3Add(Vector3Scale(f, 0.46f), Vector3Scale(l, LANE_OFF)));
            head.y = h - 0.02f;
            Vector3 armMid = Vector3Lerp((Vector3){ corner.x, h - 0.02f, corner.z }, head, 0.5f);
            float armLen = 0.46f - LANE_OFF;
            bool alongX = fabsf(l.x) > 0.5f;
            DrawCube(armMid, alongX ? armLen : 0.02f, 0.02f, alongX ? 0.02f : armLen, (Color){ 120, 124, 130, 255 });
            DrawCube(head, alongX ? 0.2f : 0.05f, 0.07f, alongX ? 0.05f : 0.2f, (Color){ 40, 42, 46, 255 });
            int st = SignalState(n, din);
            Color on[3] = { { 40, 230, 160, 255 }, { 255, 200, 40, 255 }, { 255, 50, 50, 255 } };
            Color off[3] = { { 20, 60, 45, 255 }, { 70, 60, 20, 255 }, { 70, 25, 25, 255 } };
            for (int k = 0; k < 3; k++) {
                Vector3 p = Vector3Add(head, Vector3Add(Vector3Scale(l, 0.065f*(1 - k)), Vector3Scale(f, -0.03f)));
                bool lit = (k == st);
                float sz = lit ? 0.05f : 0.042f;
                DrawCube(p, alongX ? sz : 0.02f, sz, alongX ? 0.02f : sz, lit ? on[k] : off[k]);
            }
            if (n == highlightNode && din == highlightDir) DrawCubeWires(head, alongX ? 0.26f : 0.1f, 0.13f, alongX ? 0.1f : 0.26f, (Color){ 0, 255, 255, 255 });
        }
    }
}

//----------------------------------------------------------------------------------
// 車
//----------------------------------------------------------------------------------
typedef struct {
    int lane;               // 走行中の車線（交差点内なら進入元の車線）
    bool onTurn;            // 交差点内を走行中
    int route[ROUTE_N];     // この先の各交差点で出ていく方向
    float s, v;             // 区間内の位置（車の中心）と速度 [タイル/秒]
    float len, vmax;
    int model, state;
    bool committed;         // 停止線を越える判断済み（黄信号で止まれない等）
    float blockedTime;      // 行き先の車線が詰まって待っている時間
    int replans;            // 経路を引き直した回数
    float leaderGap;
    int leader;
    Vector3 pos, fwd;
} Car;

static Car cars[MAX_CARS];
static int carCount = 0;

static int ChooseOut(int m, int din)
{
    int opts[3], w[3], cnt = 0, total = 0;
    for (int d = 0; d < 4; d++) {
        if (d == Opp(din) || !hasDir[m][d]) continue;
        opts[cnt] = d; w[cnt] = (d == din) ? 2 : 1; total += w[cnt]; cnt++;
    }
    int r = Rnd()%total;
    for (int i = 0; i < cnt; i++) { if (r < w[i]) return opts[i]; r -= w[i]; }
    return opts[0];
}

static void FillRoute(Car *c, int from)
{
    // route[k] は k 個先の交差点での出口方向
    int lane = c->lane;
    for (int k = 0; k < ROUTE_N; k++) {
        int m = LaneTo(lane);
        if (k >= from) c->route[k] = ChooseOut(m, lane%4);
        lane = m*4 + c->route[k];
    }
}

typedef struct { int key; float len, start; int lane, m, din, dout; } Seg;
#define TURN_KEY(m, din, dout) (1000 + (m)*16 + (din)*4 + (dout))

static int CarKey(const Car *c) { return c->onTurn ? TURN_KEY(LaneTo(c->lane), c->lane%4, c->route[0]) : c->lane; }

// 車の現在区間から先の区間列（距離 maxDist まで）
static int BuildSegs(const Car *c, Seg *segs, int maxSegs, float maxDist)
{
    int n = 0, lane = c->lane, k = 0;
    bool turn = c->onTurn;
    float start = -c->s;
    while (n < maxSegs && start < maxDist && k < ROUTE_N) {
        int m = LaneTo(lane);
        if (!turn) segs[n++] = (Seg){ lane, LANE_LEN, start, lane, -1, -1, -1 };
        else {
            int din = lane%4, dout = c->route[k];
            segs[n++] = (Seg){ TURN_KEY(m, din, dout), TurnLen(m, din, dout), start, -1, m, din, dout };
            lane = m*4 + dout; k++;
        }
        start += segs[n - 1].len;
        turn = !turn;
    }
    return n;
}

static Vector3 SegPoint(const Seg *g, float s, Vector3 *fwd)
{
    if (g->lane >= 0) { if (fwd) *fwd = DIRV[g->lane%4]; return LanePoint(g->lane, s); }
    return TurnPoint(g->m, g->din, g->dout, s, fwd);
}

static void UpdateCarPose(Car *c)
{
    if (!c->onTurn) { c->pos = LanePoint(c->lane, c->s); c->fwd = DIRV[c->lane%4]; }
    else c->pos = TurnPoint(LaneTo(c->lane), c->lane%4, c->route[0], c->s, &c->fwd);
}

static void SpawnCars(int count)
{
    carCount = 0;
    int tries = 0;
    while (carCount < count && tries++ < 5000) {
        int lane = Rnd()%LANES;
        if (!hasDir[lane/4][lane%4]) continue;
        float s = 0.3f + Rndf()*(LANE_LEN - 0.9f);
        bool ok = true;
        for (int i = 0; i < carCount; i++) if (cars[i].lane == lane && fabsf(cars[i].s - s) < 0.75f) ok = false;
        if (!ok) continue;
        Car *c = &cars[carCount];
        memset(c, 0, sizeof(*c));
        c->lane = lane; c->s = s;
        c->model = (carCount == 0) ? EGO_MODEL : (int)(Rnd()%(NCARM - 1));
        c->len = carLen[c->model];
        c->vmax = (carCount == 0) ? 1.5f : 1.25f + Rndf()*0.45f;
        c->v = c->vmax*0.5f;
        c->leader = -1;
        FillRoute(c, 0);
        UpdateCarPose(c);
        carCount++;
    }
}

static float Idm(float v, float v0, float gap, float dv)
{
    const float a = 1.2f, b = 2.0f, s0 = 0.1f, T = 0.8f;
    float acc = a*(1.0f - powf(v/fmaxf(v0, 0.05f), 4));
    if (gap < 20.0f) {
        float ss = s0 + fmaxf(0.0f, v*T + v*dv/(2.0f*sqrtf(a*b)));
        float r = ss/fmaxf(gap, 0.01f);
        acc -= a*r*r;
    }
    return Clamp(acc, -8.0f, a);
}

// 車線 lane の手前側の空き（先頭から入ってくる車の余地）
static float LaneRoom(int lane, const Car *self)
{
    float room = LANE_LEN;
    int m = lane/4, dout = lane%4;
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == self) continue;
        if (!o->onTurn && o->lane == lane) room = fminf(room, o->s - o->len*0.5f);
    }
    // 交差点内からこの車線に入ろうとしている車の分を差し引く
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o != self && o->onTurn && LaneTo(o->lane) == m && o->route[0] == dout) room -= o->len + 0.15f;
    }
    return room;
}

// 直進・左折時: 対向から右折してきて自分の前を横切っている車がいるか
static bool CrossingRightTurner(int m, int din, const Car *self)
{
    int oppDir = Opp(din);
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == self || LaneTo(o->lane) != m || o->lane%4 != oppDir || o->route[0] != RightDir(oppDir)) continue;
        if (o->onTurn && o->s < TurnLen(m, oppDir, o->route[0])*0.85f) return true;
        if (!o->onTurn && o->committed) return true;    // 停止線で右折開始を決めた車
    }
    return false;
}

// 右折時: 対向の直進・左折車が来ていないか、対向の右折車が先に曲がり始めていないか
static bool OncomingTraffic(int m, int din, const Car *self)
{
    int oppDir = Opp(din);              // 対向車の進行方向
    int far = Neighbor(m, din);         // 対向車の来る交差点
    if (far < 0) return false;
    int oncomingLane = far*4 + oppDir;
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == self) continue;
        bool oRight = (o->route[0] == RightDir(oppDir));
        if (!o->onTurn && o->lane == oncomingLane) {
            float dist = LANE_LEN - o->s - o->len*0.5f;
            if (o->committed && dist < 0.6f) return true;   // 停止線を越えると決めた車（右折車同士は先着順）
            // 直進・左折: 動いていて 3 秒以内に交差点に入ってくる車にだけ譲る（止まっている車を待ち続けない）
            if (!oRight && o->v > 0.15f && dist < o->v*3.0f + 0.3f) return true;
        }
        if (o->onTurn && LaneTo(o->lane) == m && o->lane%4 == oppDir &&
            (!oRight || o->s < TurnLen(m, oppDir, o->route[0])*0.85f)) return true;
    }
    return false;
}

//----------------------------------------------------------------------------------
// 歩行者: 交差点の四隅（コーナー）を結ぶ歩道と横断歩道のグラフを歩き回る
//----------------------------------------------------------------------------------
#define MAX_PEDS    120
#define CORNER_OFF  0.44f       // コーナー（歩道の角）の位置
#define CROSS_OFF   0.44f       // 歩行者が歩く線（横断歩道の縞 0.3〜0.4 の外縁。右折車の後部が振り出しても当たらない位置）
#define PED_SCALE   0.32f
#define PED_SPEED   0.16f       // タイル/秒 ≒ 1.4m/s
enum { PL_SIDEWALK, PL_CROSSWALK };
typedef struct { int to, type, node, arm; } PedLink;
static PedLink pedLinks[NODES*4][3];
static int pedLinkCount[NODES*4];

enum { PS_WALK, PS_WAIT };
typedef struct {
    int corner, prev;           // 今いる（向かっている区間の出発）コーナー、1 つ前のコーナー
    PedLink link;               // 歩いている区間
    Vector3 wp[4]; int nwp;     // 区間の折れ線
    float s, speed, side;       // 折れ線上の位置、速度、左右のずれ
    int state, model;
    float animTime;
    Vector3 pos, fwd;
} Ped;
static Ped peds[MAX_PEDS];
static int pedCount = 0;

static int CornerId(int n, int sx, int sz) { return n*4 + (sx > 0 ? 1 : 0) + (sz > 0 ? 2 : 0); }
static Vector3 CornerPos(int c)
{
    Vector3 p = NodePos(c/4);
    return (Vector3){ p.x + ((c & 1) ? CORNER_OFF : -CORNER_OFF), 0, p.z + ((c & 2) ? CORNER_OFF : -CORNER_OFF) };
}
static void AddPedLink(int from, int to, int type, int node, int arm)
{
    if (pedLinkCount[from] < 3) pedLinks[from][pedLinkCount[from]++] = (PedLink){ to, type, node, arm };
}
static void BuildPedGraph(void)
{
    for (int n = 0; n < NODES; n++) for (int q = 0; q < 4; q++) {
        int sx = (q & 1) ? 1 : -1, sz = (q & 2) ? 1 : -1, c = n*4 + q;
        int ax = sx > 0 ? DIR_E : DIR_W, az = sz > 0 ? DIR_S : DIR_N;
        // X 側
        if (hasDir[n][ax]) {
            AddPedLink(c, CornerId(Neighbor(n, ax), -sx, sz), PL_SIDEWALK, n, ax);
            if (degree[n] >= 3) AddPedLink(c, CornerId(n, sx, -sz), PL_CROSSWALK, n, ax);
        } else AddPedLink(c, CornerId(n, sx, -sz), PL_SIDEWALK, n, ax);
        // Z 側
        if (hasDir[n][az]) {
            AddPedLink(c, CornerId(Neighbor(n, az), sx, -sz), PL_SIDEWALK, n, az);
            if (degree[n] >= 3) AddPedLink(c, CornerId(n, -sx, sz), PL_CROSSWALK, n, az);
        } else AddPedLink(c, CornerId(n, -sx, sz), PL_SIDEWALK, n, az);
    }
}

// 横断歩道の上を渡っている歩行者がいるか（交差点 n の腕 arm）
static bool PedOnCrosswalk(int n, int arm)
{
    for (int i = 0; i < pedCount; i++) {
        const Ped *p = &peds[i];
        if (p->state == PS_WALK && p->link.type == PL_CROSSWALK && p->link.node == n && p->link.arm == arm) return true;
    }
    return false;
}

// 横断歩道の帯の上に車がいるか
static bool CarInCrosswalk(int n, int arm)
{
    Vector3 c = NodePos(n), f = DIRV[arm], l = LeftOf(arm);
    for (int i = 0; i < carCount; i++) {
        Vector3 r = Vector3Subtract(cars[i].pos, c);
        float along = Vector3DotProduct(r, f), lat = Vector3DotProduct(r, l);
        if (fabsf(along - CROSS_OFF) < 0.3f && fabsf(lat) < 0.5f) return true;   // 停止線で止まっている車（中心 0.78）は含めない
        // この腕へ曲がると決めた車・曲がっている最中の車（止まれないことがある）
        const Car *o = &cars[i];
        if (LaneTo(o->lane) == n && o->route[0] == arm && o->lane%4 != arm && (o->onTurn || o->committed)) return true;
    }
    return false;
}

// 歩行者用信号: 横断方向と平行な車の信号が青で、残り時間で渡り切れるときだけ渡り始める
static bool PedCanStart(int n, int arm)
{
    int parallel = (arm == DIR_E || arm == DIR_W) ? DIR_S : DIR_E;   // 腕を横切る向き = 腕と直交する車の流れと平行
    if (SignalState(n, parallel) != SIG_GREEN) return false;
    float t = fmodf(simTime + sigOffset[n], CYCLE);
    bool ew = (parallel == DIR_E || parallel == DIR_W);
    float ph = ew ? t : fmodf(t + CYCLE*0.5f, CYCLE);
    // 青の残り + 黄 2 秒 + 全赤 1 秒のうちに渡り切れるなら渡り始める（約 6 秒かかる）
    return (8.0f - ph) + 3.0f > 2*CORNER_OFF/(PED_SPEED*0.85f) + 0.3f;
}

// 横断歩道の前で、歩行者用信号が青なのに待っている歩行者がいるか（曲がる車はここで譲る）
static bool PedWaitingToCross(int n, int arm)
{
    bool any = false;
    for (int i = 0; i < pedCount && !any; i++) {
        const Ped *p = &peds[i];
        any = (p->state == PS_WAIT && p->link.node == n && p->link.arm == arm);
    }
    return any && PedCanStart(n, arm);
}

static void PedStartLink(Ped *p, PedLink L)
{
    p->link = L;
    Vector3 a = CornerPos(p->corner), b = CornerPos(L.to);
    p->nwp = 0;
    p->wp[p->nwp++] = a;
    if (L.type == PL_CROSSWALK) {
        // 角 → 横断歩道の端 → 反対側の端 → 角
        Vector3 c = NodePos(L.node), f = DIRV[L.arm];
        Vector3 a2 = Vector3Add(c, Vector3Scale(f, CROSS_OFF));
        Vector3 la = Vector3Subtract(a, c), lb = Vector3Subtract(b, c);
        // 腕と直交する成分だけ残す
        Vector3 pa = Vector3Subtract(la, Vector3Scale(f, Vector3DotProduct(la, f)));
        Vector3 pb = Vector3Subtract(lb, Vector3Scale(f, Vector3DotProduct(lb, f)));
        // 横断歩道の両端は歩道の角（車線の外）に置く
        p->wp[p->nwp++] = Vector3Add(a2, pa);
        p->wp[p->nwp++] = Vector3Add(a2, pb);
    }
    p->wp[p->nwp++] = b;
    p->s = 0;
    p->state = (L.type == PL_CROSSWALK) ? PS_WAIT : PS_WALK;
}

static void PedChooseNext(Ped *p)
{
    int c = p->corner, n = pedLinkCount[c], opts[3], k = 0;
    for (int i = 0; i < n; i++) if (pedLinks[c][i].to != p->prev) opts[k++] = i;
    if (k == 0) for (int i = 0; i < n; i++) opts[k++] = i;
    PedStartLink(p, pedLinks[c][opts[Rnd()%k]]);
}

static float PolyLen(const Ped *p)
{
    float L = 0;
    for (int i = 0; i + 1 < p->nwp; i++) L += Vector3Distance(p->wp[i], p->wp[i + 1]);
    return L;
}

static void PedPose(Ped *p)
{
    float s = p->s;
    for (int i = 0; i + 1 < p->nwp; i++) {
        float seg = Vector3Distance(p->wp[i], p->wp[i + 1]);
        if (s <= seg || i + 2 == p->nwp) {
            Vector3 d = seg > 1e-4f ? Vector3Scale(Vector3Subtract(p->wp[i + 1], p->wp[i]), 1.0f/seg) : p->fwd;
            Vector3 side = { -d.z, 0, d.x };
            p->pos = Vector3Add(Vector3Lerp(p->wp[i], p->wp[i + 1], seg > 0 ? Clamp(s/seg, 0, 1) : 0), Vector3Scale(side, p->side));
            if (p->state == PS_WALK) p->fwd = d;
            return;
        }
        s -= seg;
    }
}

static void UpdatePed(Ped *p, float dt)
{
    if (p->state == PS_WAIT) {
        // 横断歩道の手前で待つ: 歩行者信号が青で、横断歩道に車がいなければ渡る
        p->fwd = Vector3Normalize(Vector3Subtract(p->wp[2], p->wp[1]));
        if (PedCanStart(p->link.node, p->link.arm) && !CarInCrosswalk(p->link.node, p->link.arm)) p->state = PS_WALK;
    } else {
        p->s += p->speed*dt;
        p->animTime += dt;
        if (p->s >= PolyLen(p)) {
            p->prev = p->corner;
            p->corner = p->link.to;
            PedChooseNext(p);
        }
    }
    PedPose(p);
}

static void SpawnPeds(int count)
{
    pedCount = 0;
    for (int i = 0; i < count && i < MAX_PEDS; i++) {
        Ped *p = &peds[i];
        memset(p, 0, sizeof(*p));
        p->corner = Rnd()%(NODES*4);
        p->prev = -1;
        p->model = Rnd()%NPEDM;
        p->speed = PED_SPEED*(0.85f + Rndf()*0.3f);
        p->side = (Rndf() - 0.5f)*0.05f;
        p->animTime = Rndf()*2.0f;
        // 歩道区間の途中から始める
        int tries = 0;
        do { PedChooseNext(p); } while (p->link.type != PL_SIDEWALK && tries++ < 10);
        p->state = PS_WALK;
        p->s = Rndf()*PolyLen(p)*0.9f;
        p->fwd = (Vector3){ 0, 0, 1 };
        PedPose(p);
        pedCount++;
    }
}

static void UpdateCar(Car *c, float dt)
{
    Seg segs[8];
    int ns = BuildSegs(c, segs, 8, 4.0f);

    // 先行車
    float gap = 1e9f, leadV = 0;
    c->leader = -1;
    for (int i = 0; i < carCount; i++) {
        Car *o = &cars[i];
        if (o == c) continue;
        int key = CarKey(o);
        for (int k = 0; k < ns; k++) {
            if (segs[k].key != key) continue;
            float d = segs[k].start + o->s;   // segs[0].start = -c->s
            if (d <= 0) continue;
            float g = d - (c->len + o->len)*0.5f;
            if (g < gap) { gap = g; leadV = o->v; c->leader = i; }
            break;
        }
    }
    // 同じ車線から交差点に入った先行車（曲がる方向が違っても、交差点内で止まっていれば追従する）
    {
        int inLane = c->lane;
        for (int i = 0; i < carCount; i++) {
            Car *o = &cars[i];
            if (o == c || !o->onTurn || o->lane != inLane) continue;
            if (c->onTurn && o->route[0] == c->route[0]) continue;     // 同じ経路なら通常の判定で済む
            float d = c->onTurn ? o->s - c->s : (LANE_LEN - c->s) + o->s;
            if (d <= 0) continue;
            float g = d - (c->len + o->len)*0.5f;
            if (g < gap) { gap = g; leadV = o->v; c->leader = i; }
        }
    }

    // 交差点内で同じ車線に合流する車: 出口に近い方を先に行かせる
    if (c->onTurn) {
        int m = LaneTo(c->lane), din = c->lane%4, dout = c->route[0];
        float rc = TurnLen(m, din, dout) - c->s;
        for (int i = 0; i < carCount; i++) {
            Car *o = &cars[i];
            if (o == c || !o->onTurn || LaneTo(o->lane) != m || o->route[0] != dout || o->lane%4 == din) continue;
            float ro = TurnLen(m, o->lane%4, dout) - o->s;
            if (ro < rc || (ro == rc && o < c)) {
                float g = rc - ro - (c->len + o->len)*0.5f;
                if (g < gap) { gap = g; leadV = o->v; c->leader = i; }
            }
        }
    }
    c->leaderGap = gap;

    float v0 = c->vmax;
    int state = (gap < 1.2f) ? ST_FOLLOW : ST_CRUISE;
    float stopGap = 1e9f;

    if (!c->onTurn) {
        int m = LaneTo(c->lane), din = c->lane%4, dout = c->route[0];
        float distToStop = LANE_LEN - c->s - c->len*0.5f - 0.03f;
        // 曲がる前は減速
        if (dout != din) v0 = fminf(v0, sqrtf(0.55f*0.55f + 2.0f*0.9f*fmaxf(distToStop, 0)));
        if (!c->committed) {
            int sig = SignalState(m, din);
            if (sig == SIG_RED) { stopGap = distToStop; state = ST_RED; }
            else if (sig == SIG_YELLOW) {
                if (c->v > 0.3f && distToStop < c->v*c->v/(2.0f*2.5f) + 0.05f) c->committed = true;
                else { stopGap = distToStop; state = ST_YELLOW_STOP; }
            }
            if (stopGap > 1e8f) {
                bool blocked = LaneRoom(m*4 + dout, c) < c->len + 0.15f;
                c->blockedTime = blocked ? c->blockedTime + dt : 0;
                if (blocked) {
                    stopGap = distToStop; state = ST_BLOCKED;
                    // 行き先が詰まったまま 3 秒たったら、空いている別の方向へ経路を引き直す（渋滞の輪を解く）
                    if (c->blockedTime > 3.0f && distToStop < 0.3f) {
                        int opts[3], n = 0;
                        for (int d = 0; d < 4; d++)
                            if (d != Opp(din) && d != dout && hasDir[m][d] && LaneRoom(m*4 + d, c) >= c->len + 0.15f) opts[n++] = d;
                        if (n > 0) { c->route[0] = opts[Rnd()%n]; FillRoute(c, 1); c->replans++; }
                        c->blockedTime = 0;
                    }
                }
                else if (dout == RightDir(din) && OncomingTraffic(m, din, c)) { stopGap = distToStop; state = ST_YIELD; }
                else if (dout != RightDir(din) && CrossingRightTurner(m, din, c)) { stopGap = distToStop; state = ST_YIELD; }
                else if (dout != din && (PedOnCrosswalk(m, dout) || PedWaitingToCross(m, dout))) { stopGap = distToStop; state = ST_YIELD_PED; }
                else if (distToStop < 0.05f) c->committed = true;
            }
        }
    } else {
        int din = c->lane%4, dout = c->route[0], m = LaneTo(c->lane);
        if (din != dout) {
            v0 = fminf(v0, 0.6f); state = ST_TURN;
            // 曲がった先の横断歩道を歩行者が渡っていたら、手前で待つ
            if (PedOnCrosswalk(m, dout)) {
                float stopS = TurnLen(m, din, dout) - 0.24f - c->len*0.5f;
                if (c->s < stopS + 0.02f) { stopGap = fmaxf(stopS - c->s, 0.0f); state = ST_YIELD_PED; }
            }
        }
    }

    float acc = Idm(c->v, v0, gap, c->v - leadV);
    if (stopGap < 1e8f) {
        float a2 = Idm(c->v, v0, stopGap + 0.1f, c->v);
        if (a2 < acc) acc = a2;
        if (stopGap < 0.02f && c->v < 0.2f) { c->v = 0; acc = fminf(acc, 0); }
    } else if (state == ST_CRUISE || state == ST_FOLLOW) {
        // そのまま
    }
    if (gap < 0.01f) { c->v = 0; acc = fminf(acc, 0); }
    c->v = fmaxf(0.0f, c->v + acc*dt);
    if (stopGap < 1e8f && c->v*dt > stopGap + 0.02f) c->v = fmaxf(0.0f, stopGap/dt);
    c->s += c->v*dt;
    c->state = state;

    // 区間の切り替え
    for (int guard = 0; guard < 4; guard++) {
        float len = c->onTurn ? TurnLen(LaneTo(c->lane), c->lane%4, c->route[0]) : LANE_LEN;
        if (c->s < len) break;
        c->s -= len;
        if (!c->onTurn) c->onTurn = true;
        else {
            int m = LaneTo(c->lane);
            c->lane = m*4 + c->route[0];
            c->onTurn = false;
            c->committed = false;
            for (int k = 0; k < ROUTE_N - 1; k++) c->route[k] = c->route[k + 1];
            FillRoute(c, ROUTE_N - 1);
        }
    }
    UpdateCarPose(c);
}

// 歩行者の描画: 近くは歩きアニメーション付きのモデル、遠くは箱
static void DrawPed(const Ped *p, float camDist)
{
    float yaw = atan2f(p->fwd.x, p->fwd.z)*RAD2DEG;
    if (camDist > lodDistPed) {
        const BoxInfo *b = &pedBox[p->model];
        rlPushMatrix();
        rlTranslatef(p->pos.x, 0, p->pos.z);
        rlRotatef(yaw, 0, 1, 0);
        DrawShadedBox((Vector3){ 0, 0.07f, 0 }, 0.07f, 0.12f, 0.05f, b->wall, true);
        DrawShadedBox((Vector3){ 0, 0.16f, 0 }, 0.06f, 0.06f, 0.06f, (Color){ 240, 200, 170, 255 }, true);
        rlPopMatrix();
        return;
    }
    Model m = pedM[p->model];
    int anim = (p->state == PS_WALK) ? pedWalkAnim : pedIdleAnim;
    if (anim >= 0 && anim < pedAnimCount) {
        float frame = fmodf(p->animTime*60.0f*(p->state == PS_WALK ? p->speed/PED_SPEED : 1.0f), (float)pedAnims[anim].keyframeCount);
        UpdateModelAnimation(m, pedAnims[anim], frame);
    }
    DrawModelEx(m, p->pos, (Vector3){ 0, 1, 0 }, yaw, (Vector3){ PED_SCALE, PED_SCALE, PED_SCALE }, WHITE);
}

static void DrawCarModel(const Car *c, float camDist)
{
    float yaw = atan2f(c->fwd.x, c->fwd.z);
    if (camDist < lodDistCar) {
        DrawModelEx(carM[c->model], c->pos, (Vector3){ 0, 1, 0 }, yaw*RAD2DEG, (Vector3){ CAR_SCALE, CAR_SCALE, CAR_SCALE }, WHITE);
        return;
    }
    if (camDist > lodDistCarBox) {
        // さらに遠景: 車体色の箱 + 屋根色のキャビン
        const BoxInfo *b = &carBox[c->model];
        float w = (b->bb.max.x - b->bb.min.x)*CAR_SCALE, h = (b->bb.max.y - b->bb.min.y)*CAR_SCALE;
        rlPushMatrix();
        rlTranslatef(c->pos.x, c->pos.y, c->pos.z);
        rlRotatef(yaw*RAD2DEG, 0, 1, 0);
        DrawShadedBox((Vector3){ 0, h*0.3f, 0 }, w, h*0.45f, c->len, b->wall, true);
        DrawShadedBox((Vector3){ 0, h*0.7f, -c->len*0.05f }, w*0.85f, h*0.4f, c->len*0.5f, b->roof, true);
        rlPopMatrix();
        return;
    }
    // 遠景: 車体 + 簡易タイヤ
    const Model *m = &carM[c->model];
    const CarLod *L = &carLod[c->model];
    Matrix t = MatrixMultiply(MatrixMultiply(MatrixScale(CAR_SCALE, CAR_SCALE, CAR_SCALE), MatrixRotateY(yaw)), MatrixTranslate(c->pos.x, c->pos.y, c->pos.z));
    DrawMesh(m->meshes[L->body], m->materials[m->meshMaterial[L->body]], t);
    for (int w = 0; w < L->wheelCount; w++) {
        BoundingBox b = L->wheel[w];
        float r = (b.max.y - b.min.y)*0.5f;
        // 円柱は +Y 方向に伸びるので Z 軸まわり -90° で +X 方向へ
        Matrix wt = MatrixMultiply(MatrixScale(r, b.max.x - b.min.x, r), MatrixRotateZ(-PI/2));
        wt = MatrixMultiply(wt, MatrixTranslate(b.min.x, (b.min.y + b.max.y)*0.5f, (b.min.z + b.max.z)*0.5f));
        DrawMesh(wheelMesh, wheelMat, MatrixMultiply(wt, t));
    }
}

static void SetupCarLod(int i)
{
    Model *m = &carM[i];
    CarLod *L = &carLod[i];
    L->body = 0;
    for (int k = 1; k < m->meshCount; k++) if (m->meshes[k].triangleCount > m->meshes[L->body].triangleCount) L->body = k;
    L->wheelCount = 0;
    for (int k = 0; k < m->meshCount && L->wheelCount < 4; k++) if (k != L->body) L->wheel[L->wheelCount++] = GetMeshBoundingBox(m->meshes[k]);
}

// 向き付きの枠（検知ボックス）
static void DrawOrientedBox(const Car *c, Color col)
{
    float yaw = atan2f(c->fwd.x, c->fwd.z)*RAD2DEG;
    BoundingBox bb = GetModelBoundingBox(carM[c->model]);
    float w = (bb.max.x - bb.min.x)*CAR_SCALE + 0.04f, h = (bb.max.y - bb.min.y)*CAR_SCALE + 0.03f;
    rlPushMatrix();
    rlTranslatef(c->pos.x, c->pos.y, c->pos.z);
    rlRotatef(yaw, 0, 1, 0);
    DrawCubeWires((Vector3){ 0, h*0.5f, 0 }, w, h, c->len + 0.04f, col);
    rlPopMatrix();
}

// 地面に貼る帯（予定経路）
static void DrawRibbon(const Vector3 *pts, int n, float width, Color col)
{
    for (int i = 0; i + 1 < n; i++) {
        Vector3 d = Vector3Subtract(pts[i + 1], pts[i]);
        if (Vector3Length(d) < 1e-4f) continue;
        d = Vector3Normalize(d);
        Vector3 side = { -d.z*width*0.5f, 0, d.x*width*0.5f };
        Vector3 a = Vector3Add(pts[i], side), b = Vector3Subtract(pts[i], side);
        Vector3 c2 = Vector3Add(pts[i + 1], side), e = Vector3Subtract(pts[i + 1], side);
        DrawTriangle3D(a, b, c2, col); DrawTriangle3D(c2, b, e, col);
        DrawTriangle3D(a, c2, b, col); DrawTriangle3D(c2, e, b, col);
    }
}

//----------------------------------------------------------------------------------
// カメラ・UI
//----------------------------------------------------------------------------------
enum { CAM_CHASE, CAM_ORBIT, CAM_TOP, CAM_FRONT, CAM_COUNT };
static const char *CAM_NAME[CAM_COUNT] = { "CHASE", "ORBIT", "TOP", "FRONT" };
static int camMode = CAM_CHASE;
static Camera3D cam = { 0 };
static float orbitYaw = 0.7f, orbitPitch = 0.75f, orbitDist = 18.0f;
static Vector3 chasePos, chaseTarget;
static bool paused = false;
static int dbg = 0;
static float simSpeed = 1.0f;

static int screenW = 960, screenH = 540;

static Rectangle ButtonRect(int i) { return (Rectangle){ (float)(screenW - CAM_COUNT*84 - 10 + i*84), 10, 78, 30 }; }

// 自車の前方カメラ（フロントガラス上部あたり、少し下向き）。VLA の入力画像に相当する
static RenderTexture2D frontRT = { 0 };
static int frontW = 0, frontH = 0;
static float frontHFov = 90;               // 前方カメラの水平画角（度）。16:9 で 35mm 換算 約 18mm
static unsigned char *frontPixels = NULL;   // vla_capture() の結果（RGBA、上から下）
static long frameNo = 0;

static Camera3D FrontCamera(const Car *ego)
{
    Vector3 f = ego->fwd;
    Camera3D c = { 0 };
    c.position = (Vector3){ ego->pos.x + f.x*ego->len*0.12f, 0.155f, ego->pos.z + f.z*ego->len*0.12f };
    c.target = (Vector3){ c.position.x + f.x*4.0f, 0.03f, c.position.z + f.z*4.0f };
    c.up = (Vector3){ 0, 1, 0 };
    c.fovy = 2*atanf(tanf(frontHFov*0.5f*DEG2RAD)*9/16)*RAD2DEG;   // 16:9 の水平画角から垂直画角へ
    c.projection = CAMERA_PERSPECTIVE;
    return c;
}

static bool UiButton(Rectangle r, const char *label, bool active)
{
    Vector2 mp = GetMousePosition();
    bool hover = CheckCollisionPointRec(mp, r);
    DrawRectangleRec(r, active ? (Color){ 0, 170, 200, 230 } : (hover ? (Color){ 60, 70, 90, 230 } : (Color){ 20, 24, 34, 200 }));
    DrawRectangleLinesEx(r, 1, (Color){ 0, 220, 255, 200 });
    int tw = MeasureText(label, 16);
    DrawText(label, (int)(r.x + (r.width - tw)/2), (int)(r.y + 8), 16, RAYWHITE);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

static void UpdateCameraMode(float dt)
{
    const Car *ego = &cars[0];
    Vector3 f = ego->fwd;
    if (camMode == CAM_CHASE) {
        Vector3 wantPos = Vector3Add(ego->pos, (Vector3){ -f.x*1.9f, 1.05f, -f.z*1.9f });
        Vector3 wantTgt = Vector3Add(ego->pos, (Vector3){ f.x*1.6f, 0.15f, f.z*1.6f });
        float k = 1.0f - expf(-dt*3.0f);
        chasePos = Vector3Lerp(chasePos, wantPos, k);
        chaseTarget = Vector3Lerp(chaseTarget, wantTgt, k);
        cam.position = chasePos; cam.target = chaseTarget; cam.fovy = 55;
    } else if (camMode == CAM_FRONT) {
        cam = FrontCamera(ego);
    } else if (camMode == CAM_TOP) {
        cam.target = ego->pos;
        cam.position = Vector3Add(ego->pos, (Vector3){ 0.01f, 7.0f, 2.2f });
        cam.fovy = 45;
        if (dbg & 32) {                       // 確認用: 街全体を真上から
            cam.target = (Vector3){ (MAP - 1)*0.5f, 0, (MAP - 1)*0.5f };
            cam.position = (Vector3){ (MAP - 1)*0.5f, 40, (MAP - 1)*0.5f + 0.01f };
            cam.fovy = 27;
        }
        if ((dbg & 16) && pedCount > 0) {     // 確認用: 歩行者 0 番を近くから見る
            cam.target = peds[0].pos;
            cam.position = Vector3Add(peds[0].pos, (Vector3){ 0.6f, 0.7f, 0.9f });
        }
    } else {
        Vector2 md = GetMouseDelta();
        bool overUi = GetMousePosition().y < 50;
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !overUi) { orbitYaw -= md.x*0.008f; orbitPitch = Clamp(orbitPitch + md.y*0.006f, 0.15f, 1.45f); }
        orbitDist = Clamp(orbitDist - GetMouseWheelMove()*1.2f, 4.0f, 40.0f);
        Vector3 c = { (MAP - 1)*0.5f, 0, (MAP - 1)*0.5f };
        cam.target = c;
        cam.position = (Vector3){ c.x + cosf(orbitPitch)*sinf(orbitYaw)*orbitDist, sinf(orbitPitch)*orbitDist, c.z + cosf(orbitPitch)*cosf(orbitYaw)*orbitDist };
        cam.fovy = 45;
    }
}

static void DrawWorldBody(bool overlays, bool drawEgo, const Seg *segs, int ns, int egoNode, int egoDir)
{
    const Car *ego = &cars[0];
    DrawPlane((Vector3){ (MAP - 1)*0.5f, -0.01f, (MAP - 1)*0.5f }, (Vector2){ MAP + 6.0f, MAP + 6.0f }, (Color){ 104, 160, 92, 255 });
    if (!(dbg & 1)) for (int i = 0; i < instCount; i++) {
        float d = CullSphere(inst[i].center, inst[i].radius);
        if (d < 0) continue;
        if (inst[i].box && d > (inst[i].box->flat ? lodDistBuilding : lodDistHouse)) { DrawHouseBox(inst[i].box, inst[i].pos, inst[i].rot, inst[i].scale); continue; }
        Model *m = inst[i].m;
        DrawModelEx(*m, inst[i].pos, (Vector3){ 0, 1, 0 }, inst[i].rot, (Vector3){ inst[i].scale, inst[i].scale, inst[i].scale }, WHITE);
    }
    if (!(dbg & 2)) DrawSignals(overlays ? egoNode : -1, egoDir);   // 検出枠はオーバーレイ扱い

    if (overlays) {
    // 予定経路
    Vector3 path[96];
    int np = 0;
    for (int k = 0; k < ns && np < 96; k++) {
        float s0 = (k == 0) ? ego->s : 0;
        for (float s = s0; s <= segs[k].len && np < 96; s += 0.12f) {
            Vector3 p = SegPoint(&segs[k], s, NULL); p.y = 0.03f;
            path[np++] = p;
        }
    }
    DrawRibbon(path, np, 0.1f, (Color){ 0, 230, 140, 200 });
    }

    // 周辺検知
    for (int i = 0; i < carCount; i++) {
        float cd = CullSphere(Vector3Add(cars[i].pos, (Vector3){ 0, 0.12f, 0 }), cars[i].len*0.6f);
        if (cd >= 0 && !(dbg & 4) && (i != 0 || drawEgo)) DrawCarModel(&cars[i], cd);
        if (i == 0 || !overlays) continue;
        float d = Vector3Distance(cars[i].pos, ego->pos);
        if (d < 3.5f) {
            Color col = (i == ego->leader) ? (Color){ 255, 60, 60, 255 } : (d < 1.6f ? (Color){ 255, 210, 0, 255 } : (Color){ 0, 220, 255, 255 });
            DrawOrientedBox(&cars[i], col);
        }
    }
    // 歩行者（自車の近くは橙の検知枠）
    for (int i = 0; i < pedCount; i++) {
        float cd = CullSphere(Vector3Add(peds[i].pos, (Vector3){ 0, 0.1f, 0 }), 0.15f);
        if (cd >= 0 && !(dbg & 8)) DrawPed(&peds[i], cd);
        if (overlays && Vector3Distance(peds[i].pos, ego->pos) < 3.5f) {
            rlPushMatrix();
            rlTranslatef(peds[i].pos.x, 0, peds[i].pos.z);
            rlRotatef(atan2f(peds[i].fwd.x, peds[i].fwd.z)*RAD2DEG, 0, 1, 0);
            DrawCubeWires((Vector3){ 0, 0.11f, 0 }, 0.12f, 0.23f, 0.09f, (Color){ 255, 150, 30, 255 });
            rlPopMatrix();
        }
    }
    if (!overlays) return;
    if (drawEgo) DrawOrientedBox(ego, (Color){ 0, 255, 140, 255 });
    DrawCircle3D((Vector3){ ego->pos.x, 0.025f, ego->pos.z }, 3.5f, (Vector3){ 1, 0, 0 }, 90, (Color){ 0, 220, 255, 120 });
}

// 3D の街を描く。overlays=false はカメラ生画像（経路や検知枠なし）、drawEgo=false は自車を描かない
static void DrawWorld(Camera3D c, float aspect, bool overlays, bool drawEgo, const Seg *segs, int ns, int egoNode, int egoDir)
{
    PrepareCull(c, aspect);
    BeginMode3D(c);
    DrawWorldBody(overlays, drawEgo, segs, ns, egoNode, egoDir);
    EndMode3D();
}

static bool InFrontOfCam(Vector3 p)
{
    return Vector3DotProduct(Vector3Subtract(p, cam.position), Vector3Subtract(cam.target, cam.position)) > 0;
}

static void RenderFrontCamera(const Seg *segs, int ns, int egoNode, int egoDir)
{
    BeginTextureMode(frontRT);
    ClearBackground((Color){ 150, 200, 235, 255 });
    DrawWorld(FrontCamera(&cars[0]), (float)frontW/frontH, false, false, segs, ns, egoNode, egoDir);
    EndTextureMode();
}

//----------------------------------------------------------------------------------
// VLA 用の外部 API（JS から Module._vla_xxx() で呼ぶ）
//----------------------------------------------------------------------------------
// 前方カメラを今の状態で描き、RGBA（上の行から、frontW*frontH*4 バイト）へのポインタを返す
EXPORT unsigned char *vla_capture(void)
{
    if (frontW <= 0) return NULL;
    const Car *ego = &cars[0];
    Seg segs[10];
    int ns = BuildSegs(ego, segs, 10, 7.0f);
    BeginTextureMode(frontRT);
    ClearBackground((Color){ 150, 200, 235, 255 });
    DrawWorld(FrontCamera(ego), (float)frontW/frontH, false, false, segs, ns, -1, 0);
    rlDrawRenderBatchActive();
    RL_FREE(frontPixels);
    frontPixels = rlReadScreenPixels(frontW, frontH);   // FBO を読む（GL は下の行からなので上下反転される）
    EndTextureMode();
    if (rlGetVersion() == RL_OPENGL_SOFTWARE) {         // rlsw は元から上の行からなので反転を戻す
        int stride = frontW*4;
        unsigned char tmp[1280*4];
        for (int y = 0; y < frontH/2; y++) {
            unsigned char *a = frontPixels + y*stride, *b = frontPixels + (frontH - 1 - y)*stride;
            memcpy(tmp, a, stride); memcpy(a, b, stride); memcpy(b, tmp, stride);
        }
    }
    return frontPixels;
}
EXPORT int vla_width(void) { return frontW; }
EXPORT int vla_height(void) { return frontH; }

// 自車の状態を JSON で返す（速度 km/h、状態、先行車距離 m、信号、位置、向き）
EXPORT const char *vla_state(void)
{
    const Car *ego = &cars[0];
    int node = ego->onTurn ? -1 : LaneTo(ego->lane), dir = ego->lane%4;
    const char *sig = "none";
    if (node >= 0 && degree[node] >= 3) sig = (const char *[]){ "green", "yellow", "red" }[SignalState(node, dir)];
    static char buf[512];
    snprintf(buf, sizeof buf,
        "{\"t\":%.2f,\"speed_kmh\":%.1f,\"state\":\"%s\",\"lead_gap_m\":%.1f,\"signal\":\"%s\",\"signal_dist_m\":%.1f,"
        "\"x_m\":%.2f,\"z_m\":%.2f,\"heading_deg\":%.1f,\"in_intersection\":%s}",
        simTime, ego->v*TILE_M*3.6f, STATE_NAME[ego->state], ego->leaderGap < 50 ? ego->leaderGap*TILE_M : -1.0f, sig,
        node >= 0 ? (LANE_LEN - ego->s)*TILE_M : -1.0f, ego->pos.x*TILE_M, ego->pos.z*TILE_M,
        atan2f(ego->fwd.x, -ego->fwd.z)*RAD2DEG, ego->onTurn ? "true" : "false");
    return buf;
}
// 一時停止の切り替え（推論待ちの間に止めるなど）
EXPORT void vla_pause(int p) { paused = p != 0; }

//----------------------------------------------------------------------------------
// メインループ
//----------------------------------------------------------------------------------
static void UpdateDrawFrame(void)
{
    float dt = fminf(GetFrameTime(), 0.05f);
    if (IsKeyPressed(KEY_C)) camMode = (camMode + 1)%CAM_COUNT;
    if (IsKeyPressed(KEY_ONE)) camMode = CAM_CHASE;
    if (IsKeyPressed(KEY_TWO)) camMode = CAM_ORBIT;
    if (IsKeyPressed(KEY_THREE)) camMode = CAM_TOP;
    if (IsKeyPressed(KEY_FOUR)) camMode = CAM_FRONT;
    if (IsKeyPressed(KEY_SPACE)) paused = !paused;

    if (!paused) {
        float sdt = dt*simSpeed*0.5f;
        for (int step = 0; step < 2; step++) {
            simTime += sdt;
            for (int i = 0; i < carCount; i++) UpdateCar(&cars[i], sdt);
            for (int i = 0; i < pedCount; i++) UpdatePed(&peds[i], sdt);
        }
    }
    UpdateCameraMode(dt);

    const Car *ego = &cars[0];
    Seg segs[10];
    int ns = BuildSegs(ego, segs, 10, 7.0f);
    int egoNode = ego->onTurn ? -1 : LaneTo(ego->lane), egoDir = ego->lane%4;

    // 前方カメラ（ソフトウェア描画では 1 フレームおきに更新）
    bool sw = rlGetVersion() == RL_OPENGL_SOFTWARE;
    if (frontW > 0 && camMode != CAM_FRONT && (!sw || frameNo%2 == 0)) RenderFrontCamera(segs, ns, egoNode, egoDir);
    frameNo++;

    BeginDrawing();
    ClearBackground((Color){ 150, 200, 235, 255 });
    DrawWorld(cam, (float)screenW/screenH, true, camMode != CAM_FRONT, segs, ns, egoNode, egoDir);

    // 距離ラベル
    for (int i = 1; i < carCount; i++) {
        float d = Vector3Distance(cars[i].pos, ego->pos);
        if (d >= 3.5f) continue;
        if (!InFrontOfCam(cars[i].pos)) continue;
        Vector2 sp = GetWorldToScreen(Vector3Add(cars[i].pos, (Vector3){ 0, 0.42f, 0 }), cam);
        if (sp.x < 0 || sp.y < 0 || sp.x > screenW || sp.y > screenH) continue;
        const char *t = TextFormat("#%02d %.0fm %.0fkm/h", i, d*TILE_M, cars[i].v*TILE_M*3.6f);
        int tw = MeasureText(t, 10);
        DrawRectangle((int)sp.x - tw/2 - 3, (int)sp.y - 7, tw + 6, 14, Fade(BLACK, 0.55f));
        DrawText(t, (int)sp.x - tw/2, (int)sp.y - 5, 10, (i == ego->leader) ? (Color){ 255, 120, 120, 255 } : RAYWHITE);
    }

    for (int i = 0; i < pedCount; i++) {
        float d = Vector3Distance(peds[i].pos, ego->pos);
        if (d >= 3.5f) continue;
        if (!InFrontOfCam(peds[i].pos)) continue;
        Vector2 sp = GetWorldToScreen(Vector3Add(peds[i].pos, (Vector3){ 0, 0.28f, 0 }), cam);
        if (sp.x < 0 || sp.y < 0 || sp.x > screenW || sp.y > screenH) continue;
        const char *t = TextFormat("PED %.0fm", d*TILE_M);
        int tw = MeasureText(t, 10);
        DrawRectangle((int)sp.x - tw/2 - 3, (int)sp.y - 7, tw + 6, 14, Fade(BLACK, 0.55f));
        DrawText(t, (int)sp.x - tw/2, (int)sp.y - 5, 10, (Color){ 255, 180, 80, 255 });
    }

    // HUD
    DrawRectangle(10, 10, 290, 50, Fade(BLACK, 0.55f));
    DrawText("AUTONOMOUS CITY DEMO", 18, 16, 16, RAYWHITE);
    const char *rname = rlGetVersion() == RL_OPENGL_SOFTWARE ? "Software (rlsw)" : "WebGL";
    DrawText(TextFormat("%s  FPS %d  cars %d  peds %d", rname, GetFPS(), carCount, pedCount), 18, 38, 14, LIME);

    int py = screenH - 118;
    DrawRectangle(10, py, 320, 108, Fade(BLACK, 0.6f));
    DrawText("EGO VEHICLE", 18, py + 8, 14, (Color){ 0, 255, 140, 255 });
    const char *spd = TextFormat("%.0f km/h", ego->v*TILE_M*3.6f);
    DrawText(spd, 18, py + 26, 30, RAYWHITE);
    DrawText(STATE_NAME[ego->state], 18 + MeasureText(spd, 30) + 14, py + 36, 14, (ego->state >= ST_RED && ego->state <= ST_BLOCKED) ? (Color){ 255, 120, 80, 255 } : (Color){ 160, 230, 255, 255 });
    const char *gapText = (ego->leaderGap < 50) ? TextFormat("lead gap: %.1f m", ego->leaderGap*TILE_M) : "lead gap: --";
    DrawText(gapText, 18, py + 62, 14, LIGHTGRAY);
    DrawText(TextFormat("replans: %d", ego->replans), 200, py + 62, 14, LIGHTGRAY);
    if (egoNode >= 0 && degree[egoNode] >= 3) {
        int sg = SignalState(egoNode, egoDir);
        const char *sn[] = { "GREEN", "YELLOW", "RED" };
        Color sc[] = { { 40, 230, 160, 255 }, { 255, 200, 40, 255 }, { 255, 70, 70, 255 } };
        DrawText(TextFormat("next signal: %s  (%.0f m)", sn[sg], (LANE_LEN - ego->s)*TILE_M), 18, py + 82, 14, sc[sg]);
    } else DrawText(ego->onTurn ? "in intersection" : "next: no signal", 18, py + 82, 14, LIGHTGRAY);

    // 前方カメラのワイプ（クリックで FRONT 全画面に）
    if (frontW > 0 && camMode != CAM_FRONT) {
        float pw = screenW*0.3f, ph = pw*frontH/frontW;
        Rectangle r = { screenW - pw - 10, 50, pw, ph };
        DrawRectangle((int)r.x - 2, (int)r.y - 2, (int)pw + 4, (int)ph + 22, Fade(BLACK, 0.7f));
        DrawTexturePro(frontRT.texture, (Rectangle){ 0, 0, (float)frontW, -(float)frontH }, r, (Vector2){ 0 }, 0, WHITE);
        DrawText(TextFormat("FRONT CAMERA  %dx%d", frontW, frontH), (int)r.x + 4, (int)(r.y + ph + 4), 12, (Color){ 0, 255, 140, 255 });
        if (CheckCollisionPointRec(GetMousePosition(), r) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) camMode = CAM_FRONT;
    }
    if (camMode == CAM_FRONT) DrawText("EGO FRONT CAMERA", screenW - 170, 48, 14, (Color){ 0, 255, 140, 255 });

    for (int i = 0; i < CAM_COUNT; i++) if (UiButton(ButtonRect(i), CAM_NAME[i], camMode == i)) camMode = i;
    DrawText("1/2/3/4 or C: camera   drag/wheel: orbit   SPACE: pause", screenW - 420, screenH - 22, 12, (Color){ 30, 30, 40, 255 });
    EndDrawing();
}

static Model LoadKit(const char *dir, const char *name)
{
    return LoadModel(TextFormat("assets/%s/%s.glb", dir, name));
}

int main(void)
{
    rngState = (unsigned int)QueryParam(2, 7);
    int nCars = Clamp(QueryParam(1, 44), 1, MAX_CARS);
    int nPeds = Clamp(QueryParam(6, 48), 0, MAX_PEDS);
    camMode = QueryParam(0, CAM_CHASE)%CAM_COUNT;
    dbg = QueryParam(3, 0);
    screenW = Clamp(QueryParam(4, screenW), 320, 1920); screenH = screenW*9/16;

    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(screenW, screenH, "autonomous city demo");

    for (int i = 0; i < RM_COUNT; i++) roadM[i] = LoadKit("roads", ROAD_FILES[i]);
    for (int i = 0; i < NCOMM; i++) commM[i] = LoadKit("commercial", COMM_FILES[i]);
    for (int i = 0; i < NSKY; i++) skyM[i] = LoadKit("commercial", SKY_FILES[i]);
    Image subTex = LoadImage("assets/suburban/Textures/colormap.png");
    for (int i = 0; i < NSUB; i++) { subM[i] = LoadKit("suburban", SUB_FILES[i]); subBox[i] = AnalyzeModel(&subM[i], subTex); }
    UnloadImage(subTex);
    for (int i = 0; i < NTREE; i++) treeM[i] = LoadKit("suburban", TREE_FILES[i]);
    for (int i = 0; i < NCARM; i++) {
        carM[i] = LoadKit("cars", CAR_FILES[i]);
        BoundingBox bb = GetModelBoundingBox(carM[i]);
        carLen[i] = (bb.max.z - bb.min.z)*CAR_SCALE;
        SetupCarLod(i);
    }
    Image carTex = LoadImage("assets/cars/Textures/colormap.png");
    for (int i = 0; i < NCARM; i++) carBox[i] = AnalyzeModel(&carM[i], carTex);
    UnloadImage(carTex);
    // 歩行者（全員同じ骨格なので、アニメーションは 1 人分を共有）
    Image pedTex = LoadImage("assets/people/Textures/colormap.png");
    for (int i = 0; i < NPEDM; i++) { pedM[i] = LoadKit("people", PED_FILES[i]); pedBox[i] = AnalyzeModel(&pedM[i], pedTex); }
    UnloadImage(pedTex);
    pedAnims = LoadModelAnimations("assets/people/character-male-a.glb", &pedAnimCount);
    for (int i = 0; i < pedAnimCount; i++) {
        if (strcmp(pedAnims[i].name, "walk") == 0) pedWalkAnim = i;
        if (strcmp(pedAnims[i].name, "idle") == 0) pedIdleAnim = i;
    }
    Image commTex = LoadImage("assets/commercial/Textures/colormap.png");
    for (int i = 0; i < NCOMM; i++) { commBox[i] = AnalyzeModel(&commM[i], commTex); commBox[i].flat = true; }
    for (int i = 0; i < NSKY; i++) { skyBox[i] = AnalyzeModel(&skyM[i], commTex); skyBox[i].flat = true; }
    UnloadImage(commTex);
    wheelMesh = GenMeshCylinder(1.0f, 1.0f, 8);
    wheelMat = LoadMaterialDefault();
    wheelMat.maps[MATERIAL_MAP_DIFFUSE].color = (Color){ 45, 45, 52, 255 };
    // ソフトウェア描画では遠くを簡易モデルに（?lod=0 で無効、?lod=1 で WebGL でも有効）
    int lodMode = QueryParam(5, rlGetVersion() == RL_OPENGL_SOFTWARE ? 1 : 0);
    if (lodMode) { lodDistBuilding = 12.0f; lodDistCar = 2.5f; lodDistHouse = 8.0f; lodDistCarBox = 7.0f; lodDistPed = 4.0f; }

    BuildNetwork();
    BuildCity();
    SpawnCars(nCars);
    BuildPedGraph();
    SpawnPeds(nPeds);

    // 前方カメラ（?fcam=幅 で解像度、0 でワイプなし。高さは 16:9）
    frontW = Clamp(QueryParam(7, 320), 0, 1280); frontH = frontW*9/16;
    if (frontW > 0) frontRT = LoadRenderTexture(frontW, frontH);
    frontHFov = Clamp(QueryParam(8, 90), 30, 150);   // ?fov=水平画角（度）

    cam.up = (Vector3){ 0, 1, 0 };
    cam.projection = CAMERA_PERSPECTIVE;
    chasePos = Vector3Add(cars[0].pos, (Vector3){ -cars[0].fwd.x*1.9f, 1.05f, -cars[0].fwd.z*1.9f });
    chaseTarget = cars[0].pos;
    UpdateCameraMode(0);

#if defined(SIMTEST)
    {
        const float dt = 1.0f/60;
        int overlaps = 0, maxStuck = 0, pedHits = 0, pedCrossings = 0, pedMaxWait = 0;
        static float pedWait[MAX_PEDS];
        static float stuck[MAX_CARS];
        long passed = 0;
        int lastLane[MAX_CARS];
        for (int i = 0; i < carCount; i++) lastLane[i] = cars[i].lane;
        for (int f = 0; f < 60*60*20; f++) {        // 20 分
            simTime += dt;
            for (int i = 0; i < carCount; i++) UpdateCar(&cars[i], dt);
            for (int i = 0; i < pedCount; i++) UpdatePed(&peds[i], dt);
            // 歩行者と車の接触（車の向きに沿った矩形で判定）
            for (int k = 0; k < pedCount; k++) for (int i = 0; i < carCount; i++) {
                Vector3 r = Vector3Subtract(peds[k].pos, cars[i].pos);
                float lon = Vector3DotProduct(r, cars[i].fwd), lat = fabsf(r.x*cars[i].fwd.z - r.z*cars[i].fwd.x);
                if (fabsf(lon) < cars[i].len*0.5f && lat < 0.15f) {
                    if (pedHits < 5) printf("ped hit t=%.1f ped %d (link %d node %d arm %d st %d) car %d (lane %d turn %d out %d st %d)\n", simTime, k, peds[k].link.type, peds[k].link.node, peds[k].link.arm, peds[k].state, i, cars[i].lane, cars[i].onTurn, cars[i].route[0], cars[i].state);
                    pedHits++;
                }
            }
            for (int i = 0; i < carCount; i++) {
                if (cars[i].lane != lastLane[i]) { passed++; lastLane[i] = cars[i].lane; }
                stuck[i] = (cars[i].v < 0.01f) ? stuck[i] + dt : 0;
                if (i == 0) for (int k = 0; k < pedCount; k++) {
                    if (peds[k].state == PS_WAIT) { pedWait[k] += dt; if (pedWait[k] > pedMaxWait) pedMaxWait = (int)pedWait[k]; }
                    else { if (pedWait[k] > 0) pedCrossings++; pedWait[k] = 0; }
                }
                if (stuck[i] > maxStuck) maxStuck = (int)stuck[i];
                for (int j = i + 1; j < carCount; j++) {
                    float d = Vector3Distance(cars[i].pos, cars[j].pos);
                    if (d < (cars[i].len + cars[j].len)*0.25f) {
                        if (overlaps < 10) printf("overlap t=%.1f #%d(lane %d turn %d s %.2f out %d st %d) #%d(lane %d turn %d s %.2f out %d st %d) d=%.2f\n", simTime, i, cars[i].lane, cars[i].onTurn, cars[i].s, cars[i].route[0], cars[i].state, j, cars[j].lane, cars[j].onTurn, cars[j].s, cars[j].route[0], cars[j].state, d);
                        overlaps++;
                    }
                }
            }
            if (f%(60*60*5) == 0) {
                int st[8] = { 0 };
                for (int i = 0; i < carCount; i++) st[cars[i].state]++;
                printf("t=%5.0fs passed=%ld  cruise %d follow %d red %d yel %d yield %d blocked %d turn %d\n", simTime, passed, st[0], st[1], st[2], st[3], st[4], st[5], st[6]);
            }
        }
        float avgV = 0;
        for (int i = 0; i < carCount; i++) avgV += cars[i].v/carCount;
        for (int i = 0; i < carCount; i++) if (stuck[i] > 60) printf("stuck #%d %.0fs state %s lane %d(to node %d) turn %d s %.2f route %d leader %d gap %.2f\n", i, stuck[i], STATE_NAME[cars[i].state], cars[i].lane, LaneTo(cars[i].lane), cars[i].onTurn, cars[i].s, cars[i].route[0], cars[i].leader, cars[i].leaderGap);
        printf("done: overlaps=%d  max stuck=%ds  lane changes=%ld  avg v=%.0f km/h  ped hits=%d crossings=%d max ped wait=%ds\n", overlaps, maxStuck, passed, avgV*TILE_M*3.6f, pedHits, pedCrossings, pedMaxWait);
    }
#elif defined(BENCH)
    // ネイティブ計測用: カメラごとに 30 フレームの平均時間
    for (int m = 0; m < CAM_COUNT; m++) {
        camMode = m;
        for (int i = 0; i < 5; i++) UpdateDrawFrame();
        double t0 = GetTime();
        for (int i = 0; i < 30; i++) UpdateDrawFrame();
        printf("cam %-5s dbg %d : %.1f ms/frame\n", CAM_NAME[m], dbg, (GetTime() - t0)/30*1000);
        TakeScreenshot(TextFormat("build/bench_%d.png", m));
    }
    {   // VLA API の確認: 前方カメラ画像と状態
        unsigned char *px = vla_capture();
        if (px) ExportImage((Image){ px, frontW, frontH, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 }, "build/vla_front.png");
        printf("%s\n", vla_state());
    }
#elif defined(__EMSCRIPTEN__)
    emscripten_set_main_loop(UpdateDrawFrame, 0, 1);
#else
    SetTargetFPS(60);
    while (!WindowShouldClose()) UpdateDrawFrame();
#endif
    CloseWindow();
    return 0;
}
