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
    const k = ['cam', 'cars', 'seed', 'dbg', 'w', 'lod', 'peds', 'fcam', 'fov', 'parked', 'jay'][which];
    if (typeof location === 'undefined') {   // Node（検証用）は環境変数 CARS=… などで
        const e = (typeof process !== 'undefined') ? process.env[k.toUpperCase()] : undefined;
        return e === undefined ? def : (parseInt(e) | 0);
    }
    const v = new URLSearchParams(location.search).get(k);
    return v === null ? def : (parseInt(v) | 0);
});
#else
#define EXPORT
static int QueryParam(int which, int def) { static const char *names[] = { "CAM", "CARS", "SEED", "DBG", "W", "LOD", "PEDS", "FCAM", "FOV", "PARKED", "JAY" };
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
#define CAR_SCALE  0.16f                    // 車（幅 0.24 タイル ≒ 2.1 m）。車線 0.4 タイルに対してゆとりを持たせる
#define CAR_BOX_W  0.19f                    // 当たり判定に使う車体の幅（少し小さめ）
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
enum { ST_CRUISE, ST_FOLLOW, ST_RED, ST_YELLOW_STOP, ST_YIELD, ST_YIELD_PED, ST_BLOCKED, ST_TURN,
       ST_WAIT_PARKED, ST_PASS, ST_PARKED, ST_LEAVE, ST_WAIT_MERGE, ST_ENTER, ST_COUNT };
static const char *STATE_NAME[] = { "CRUISE", "FOLLOW", "STOP (RED)", "STOP (YELLOW)", "YIELD (RIGHT TURN)", "YIELD (PEDESTRIAN)", "WAIT (BOX BLOCKED)", "TURNING",
                                    "WAIT (PARKED CAR)", "PASS PARKED CAR", "PARKED", "LEAVING LOT", "WAIT (MERGE)", "ENTERING LOT" };
static bool IsStopState(int st) { return (st >= ST_RED && st <= ST_BLOCKED) || st == ST_WAIT_PARKED || st == ST_WAIT_MERGE; }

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
static bool lotTile[MAP][MAP];      // 駐車場のタイル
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
            // 街灯（駐車場の出入口の側には立てない）
            if (i%BLOCK == 2) {
                if (j + 1 >= MAP || !lotTile[j + 1][i]) AddInst(&roadM[RM_LIGHT], i, j + 0.45f, 0, 1);
                if (j - 1 < 0 || !lotTile[j - 1][i]) AddInst(&roadM[RM_LIGHT], i, j - 0.45f, 180, 1);
            }
        } else if (col) {
            AddInst(&roadM[RM_STRAIGHT], i, j, 90, 1);
            if (j%BLOCK == 2) {
                if (i + 1 >= MAP || !lotTile[j][i + 1]) AddInst(&roadM[RM_LIGHT], i + 0.45f, j, 90, 1);
                if (i - 1 < 0 || !lotTile[j][i - 1]) AddInst(&roadM[RM_LIGHT], i - 0.45f, j, 270, 1);
            }
        } else if (lotTile[j][i]) {
            // 駐車場（DrawLots で描く）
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
    // 路上駐車の追い越し: passIdx の駐車車両を passLane 上の s=A..B で中央へ寄せ、C..D で戻る
    int passIdx, passLane;
    float passA, passB, passC, passD;
    // 自車だけ: 駐車場の出入り（mode が CM_ROAD 以外のときは lotS が出入りの経路上の位置）
    int mode, leg;
    bool mergeWait;
    float lotS, holdTime;
} Car;
enum { CM_ROAD, CM_PARKED, CM_LOT_OUT, CM_LOT_IN };

// 他の車から見て車線上にいるか（駐車場の中の自車は見えない。出入りで車線にかかる間は lane/s の位置に止まっている車として見える）
static bool OnRoad(const Car *o)
{
    if (o->mode == CM_ROAD) return true;
    if (o->mode == CM_LOT_OUT) return o->leg == 1 && !o->mergeWait;
    if (o->mode == CM_LOT_IN) return o->lotS < 0.55f;
    return false;
}
static float LaneV(const Car *o) { return o->mode == CM_ROAD ? o->v : 0.0f; }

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

static void PlanEgoRoute(Car *c, int from);
static void FillRoute(Car *c, int from)
{
    if (c == &cars[0]) { PlanEgoRoute(c, from); return; }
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

// 追い越しで中央へ寄せる量（0..1）。s は passLane 上の車の中心
#define PASS_SHIFT 0.11f
static float PassProfile(const Car *c, float s, float *deriv)
{
    float h = 0, dh = 0;
    if (c->passIdx >= 0 && !c->onTurn && c->lane == c->passLane) {
        if (s > c->passA && s < c->passB) { float t = (s - c->passA)/(c->passB - c->passA); h = t*t*(3 - 2*t); dh = 6*t*(1 - t)/(c->passB - c->passA); }
        else if (s >= c->passB && s <= c->passC) h = 1;
        else if (s > c->passC && s < c->passD) { float t = (s - c->passC)/(c->passD - c->passC); h = 1 - t*t*(3 - 2*t); dh = -6*t*(1 - t)/(c->passD - c->passC); }
    }
    if (deriv) *deriv = dh;
    return h;
}
static void UpdateCarPose(Car *c)
{
    if (!c->onTurn) {
        int d = c->lane%4;
        float dh, h = PassProfile(c, c->s, &dh);
        c->pos = Vector3Subtract(LanePoint(c->lane, c->s), Vector3Scale(LeftOf(d), PASS_SHIFT*h));
        c->fwd = Vector3Normalize(Vector3Subtract(DIRV[d], Vector3Scale(LeftOf(d), Clamp(PASS_SHIFT*dh, -0.32f, 0.32f))));
    }
    else c->pos = TurnPoint(LaneTo(c->lane), c->lane%4, c->route[0], c->s, &c->fwd);
}

//----------------------------------------------------------------------------------
// 曲線の経路（駐車場の出入り）。rev は後退（車の向きは進む向きの逆）
//----------------------------------------------------------------------------------
typedef struct { Vector3 pts[TURN_SAMPLES + 1]; float cum[TURN_SAMPLES + 1]; bool rev; } Path;
static void BuildPath(Path *P, Vector3 p0, Vector3 t0, float k0, Vector3 p3, Vector3 t3, float k3, bool rev)
{
    Vector3 p1 = Vector3Add(p0, Vector3Scale(t0, k0)), p2 = Vector3Subtract(p3, Vector3Scale(t3, k3));
    float cum = 0;
    for (int i = 0; i <= TURN_SAMPLES; i++) {
        float t = (float)i/TURN_SAMPLES, u = 1 - t;
        Vector3 p = Vector3Add(Vector3Add(Vector3Scale(p0, u*u*u), Vector3Scale(p1, 3*u*u*t)),
                               Vector3Add(Vector3Scale(p2, 3*u*t*t), Vector3Scale(p3, t*t*t)));
        if (i > 0) cum += Vector3Distance(p, P->pts[i - 1]);
        P->pts[i] = p; P->cum[i] = cum;
    }
    P->rev = rev;
}
static float PathLen(const Path *P) { return P->cum[TURN_SAMPLES]; }
// 経路上の位置と車の向き（後退なら進む向きの逆）
static Vector3 PathPoint(const Path *P, float s, Vector3 *facing)
{
    int i = 0;
    while (i < TURN_SAMPLES - 1 && P->cum[i + 1] < s) i++;
    float seg = P->cum[i + 1] - P->cum[i];
    float t = seg > 0 ? Clamp((s - P->cum[i])/seg, 0, 1) : 0;
    if (facing) {
        Vector3 d = Vector3Normalize(Vector3Subtract(P->pts[i + 1], P->pts[i]));
        *facing = P->rev ? Vector3Negate(d) : d;
    }
    return Vector3Lerp(P->pts[i], P->pts[i + 1], t);
}

//----------------------------------------------------------------------------------
// 駐車場: 道路の左側（左側通行なので左折だけで出入りできる側）のブロックに 2 タイル分。
// 座標は u = 車線の進む向き、w = 道路から離れる向き（w=0 が駐車場の道路側の縁、車線の中心は w=-0.3）。
// 奥の列に 6 台分のスペース（頭から入れる）。自車が使うのは中ほどの 2 つ（出入りの経路が駐車場に収まる）
//----------------------------------------------------------------------------------
#define NLOT       4
#define LOT_SLOTS  6
#define SLOT_W     0.71f
#define LOT_SC     2.0f                  // 駐車場の中心の車線上の位置（s=1..3 の 2 タイル）
static const float SLOT_U[LOT_SLOTS] = { -0.825f, -0.495f, -0.165f, 0.165f, 0.495f, 0.825f };
enum { SLOT_FREE, SLOT_STATIC, SLOT_EGO, SLOT_RESERVED };
typedef struct { int lane; Vector3 o, u, w; int used[LOT_SLOTS]; } Lot;
static Lot lots[NLOT];
static int lotCount = 0;
static bool lotRoad[NODES*NODES], parkRoad[NODES*NODES];

static int RoadId(int lane) { int n = lane/4, m = LaneTo(lane); return n < m ? n*NODES + m : m*NODES + n; }
static bool EgoSlot(int k) { return k == 2 || k == 3; }
static Vector3 LotPoint(const Lot *L, float u, float w) { return Vector3Add(L->o, Vector3Add(Vector3Scale(L->u, u), Vector3Scale(L->w, w))); }
static Vector3 SlotPos(const Lot *L, int k) { return LotPoint(L, SLOT_U[k], SLOT_W); }
static float LotEntryS(int k) { return LOT_SC + SLOT_U[k] - 0.85f; }           // ここから頭から入れる
static float LotAisleU(int k) { return SLOT_U[k] - 0.6f; }                      // 後退して通路で向きを変える位置
static float LotMergeS(int k) { return LOT_SC + LotAisleU(k) + 0.85f; }         // 車線に出る位置

static void BuildLots(void)
{
    memset(lotTile, 0, sizeof lotTile);
    memset(lotRoad, 0, sizeof lotRoad);
    lotCount = 0;
    int usedBlock[GRID*GRID] = { 0 };
    for (int tries = 0; tries < 4000 && lotCount < NLOT; tries++) {
        int lane = Rnd()%LANES, n = lane/4, d = lane%4;
        if (!hasDir[n][d] || lotRoad[RoadId(lane)]) continue;
        Vector3 l = LeftOf(d), np = NodePos(n);
        int ti[2], tj[2];
        bool ok = true;
        for (int k = 0; k < 2; k++) {
            Vector3 t = Vector3Add(np, Vector3Add(Vector3Scale(DIRV[d], 2.0f + k), l));
            ti[k] = (int)roundf(t.x); tj[k] = (int)roundf(t.z);
            if (ti[k] < 0 || tj[k] < 0 || ti[k] >= MAP || tj[k] >= MAP) ok = false;
        }
        if (!ok) continue;
        int blk = (tj[0]/BLOCK)*GRID + ti[0]/BLOCK;
        if (usedBlock[blk]) continue;
        Vector3 o = Vector3Add(np, Vector3Add(Vector3Scale(DIRV[d], 0.5f + LOT_SC), Vector3Scale(l, 0.5f)));
        // 他の駐車場から離す（行き先までがそれなりの距離になるように）
        for (int i = 0; i < lotCount; i++) if (Vector3Distance(lots[i].o, o) < BLOCK*1.5f) ok = false;
        if (!ok) continue;
        usedBlock[blk] = 1;
        Lot *L = &lots[lotCount++];
        memset(L, 0, sizeof *L);
        L->lane = lane; L->u = DIRV[d]; L->w = l; L->o = o;
        for (int k = 0; k < 2; k++) lotTile[tj[k]][ti[k]] = true;
        lotRoad[RoadId(lane)] = true;
        // 止めてある車は両端だけ（自車が後退で出るとき、隣のスペースの上を車体が通るので）
        for (int k = 0; k < LOT_SLOTS; k++) L->used[k] = ((k == 0 || k == LOT_SLOTS - 1) && Rnd()%10 < 8) ? SLOT_STATIC : SLOT_FREE;
    }
}

//----------------------------------------------------------------------------------
// 止まっている車: 路上駐車（lane >= 0）と駐車場の車（lane = -1）
//----------------------------------------------------------------------------------
#define MAX_PARKED 64
#define PARK_OFF   0.11f                 // 路上駐車は車線の中心から歩道側へ寄せる
#define PARK_WAIT_GAP 0.38f              // 追い越せないとき駐車車両の後ろで空ける距離（車線に収まるなら）
#define PARK_MIN_GAP  0.2f
typedef struct { int lane; float s; int model; float len; Vector3 pos, fwd; } Parked;
static Parked parked[MAX_PARKED];
static int parkedCount = 0;

static void BuildParked(int streetCount)
{
    parkedCount = 0;
    memset(parkRoad, 0, sizeof parkRoad);
    // 駐車場の車（頭から入れてある）
    for (int i = 0; i < lotCount; i++) for (int k = 0; k < LOT_SLOTS; k++) {
        if (lots[i].used[k] != SLOT_STATIC || parkedCount >= MAX_PARKED) continue;
        Parked *P = &parked[parkedCount++];
        P->lane = -1; P->s = 0; P->model = Rnd()%(NCARM - 1); P->len = carLen[P->model];
        P->pos = SlotPos(&lots[i], k); P->fwd = lots[i].w;
    }
    // 路上駐車: 1 本の道路に 1 台まで、ブロックの中ほど。駐車場のある道路には置かない。
    // 1 つの交差点につながる道路のうち路上駐車があるのは 1 本まで（追い越し待ちどうしで交差点が詰まる輪ができないように）
    bool nodeUsed[NODES] = { 0 };
    for (int tries = 0, placed = 0; tries < 2000 && placed < streetCount && parkedCount < MAX_PARKED; tries++) {
        int lane = Rnd()%LANES;
        if (!hasDir[lane/4][lane%4] || lotRoad[RoadId(lane)] || parkRoad[RoadId(lane)]) continue;
        if (nodeUsed[lane/4] || nodeUsed[LaneTo(lane)]) continue;
        nodeUsed[lane/4] = nodeUsed[LaneTo(lane)] = true;
        Parked *P = &parked[parkedCount++];
        P->lane = lane; P->s = 1.3f + Rndf()*0.1f;
        P->model = Rnd()%(NCARM - 1); P->len = carLen[P->model];
        P->pos = Vector3Add(LanePoint(lane, P->s), Vector3Scale(LeftOf(lane%4), PARK_OFF));
        P->fwd = DIRV[lane%4];
        parkRoad[RoadId(lane)] = true;
        placed++;
    }
}

// 自車（cars[0]）の駐車場の出入り
static Path egoLeg[2];
static int egoLot = 0, egoSlot = 2, goalLot = 1, goalSlot = 2;
static int egoArrivals = 0;
static void StartLotOut(Car *c);

static void SpawnCars(int count)
{
    carCount = 0;
    int tries = 0;
    while (carCount < count && tries++ < 5000) {
        int lane = Rnd()%LANES;
        if (!hasDir[lane/4][lane%4]) continue;
        float s = 0.3f + Rndf()*(LANE_LEN - 0.9f);
        bool ok = true;
        for (int i = 1; i < carCount; i++) if (cars[i].lane == lane && fabsf(cars[i].s - s) < 0.75f) ok = false;
        for (int i = 0; i < parkedCount; i++) if (parked[i].lane == lane && fabsf(parked[i].s - s) < 0.9f) ok = false;
        if (!ok && carCount > 0) continue;
        Car *c = &cars[carCount];
        memset(c, 0, sizeof(*c));
        c->lane = lane; c->s = s; c->passIdx = -1;
        c->model = (carCount == 0) ? EGO_MODEL : (int)(Rnd()%(NCARM - 1));
        c->len = carLen[c->model];
        c->vmax = (carCount == 0) ? 1.5f : 1.25f + Rndf()*0.45f;
        c->v = c->vmax*0.5f;
        c->leader = -1;
        if (carCount == 0 && lotCount >= 2) {
            // 自車は駐車場に止まった状態から始める
            egoLot = 0; egoSlot = 2 + (int)(Rnd()%2);
            lots[egoLot].used[egoSlot] = SLOT_EGO;
            c->mode = CM_PARKED; c->state = ST_PARKED; c->v = 0; c->holdTime = 2.0f;
            c->lane = lots[egoLot].lane; c->s = LotMergeS(egoSlot);
            c->pos = SlotPos(&lots[egoLot], egoSlot); c->fwd = lots[egoLot].w;
            carCount++;
            continue;
        }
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
        if (o == self || !OnRoad(o)) continue;
        if (!o->onTurn && o->lane == lane) room = fminf(room, o->s - o->len*0.5f);
    }
    // 路上駐車の車があれば、その後ろで待てる分まで
    for (int j = 0; j < parkedCount; j++)
        if (parked[j].lane == lane) room = fminf(room, parked[j].s - parked[j].len*0.5f - PARK_MIN_GAP + 0.17f);   // 入る判定は len+0.15 なので、車体が車線に収まれば入れる
    // 交差点内からこの車線に入ろうとしている車の分を差し引く
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o != self && OnRoad(o) && o->onTurn && LaneTo(o->lane) == m && o->route[0] == dout) room -= o->len + 0.15f;
    }
    return room;
}

// 直進・左折時: 対向から右折してきて自分の前を横切っている車がいるか
static bool CrossingRightTurner(int m, int din, const Car *self)
{
    int oppDir = Opp(din);
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == self || !OnRoad(o) || LaneTo(o->lane) != m || o->lane%4 != oppDir || o->route[0] != RightDir(oppDir)) continue;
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
        if (o == self || !OnRoad(o)) continue;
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
#define PED_SCALE   0.27f
#define PED_SPEED   0.16f       // タイル/秒 ≒ 1.4m/s
enum { PL_SIDEWALK, PL_CROSSWALK, PL_JAYWALK };   // JAYWALK: ブロックの途中で道路を渡る（横断歩道なし）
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
    bool hold;                  // 立ち止まっている（道を渡る隙間待ち、駐車場を出入りする車の前）
    bool crossed;               // JAYWALK: 渡り始めた
    bool onRoad;                // JAYWALK: 車道の上にいる
    float jayWait;
} Ped;
static float jayProb = 0.25f;   // 歩道を歩き始めるときに、途中で道路を渡る確率
static int jayCount = 0;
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
        if (!OnRoad(&cars[i])) continue;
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

// ブロックの途中で道路を渡る区間にできるなら、折れ線（角 → 渡る位置 → 向かいの歩道 → 向かいの角）を作る
static bool MakeJaywalk(Ped *p, PedLink L)
{
    if (L.type != PL_SIDEWALK || L.to/4 == p->corner/4 || Rndf() >= jayProb) return false;
    int lane = L.node*4 + L.arm;
    if (lotRoad[RoadId(lane)]) return false;               // 駐車場の出入口のある道路では渡らない
    Vector3 a = CornerPos(p->corner), b = CornerPos(L.to);
    Vector3 c = NodePos(L.node), l = LeftOf(L.arm);
    float f = 0;
    bool ok = false;
    for (int t = 0; t < 4 && !ok; t++) {
        f = 0.3f + Rndf()*0.4f;
        Vector3 P1 = Vector3Lerp(a, b, f);
        ok = true;
        for (int i = 0; i < parkedCount; i++)   // 路上駐車の車のすぐ前後からは出ない
            if (parked[i].lane >= 0 && RoadId(parked[i].lane) == RoadId(lane) &&
                fabsf(Vector3DotProduct(Vector3Subtract(parked[i].pos, P1), DIRV[L.arm])) < parked[i].len*0.5f + 0.2f) ok = false;
    }
    if (!ok) return false;
    // 道路の中心線について折り返した点が向かいの歩道
    Vector3 P1 = Vector3Lerp(a, b, f);
    Vector3 P2 = Vector3Subtract(P1, Vector3Scale(l, 2*Vector3DotProduct(Vector3Subtract(P1, c), l)));
    bool alongX = (L.arm == DIR_E || L.arm == DIR_W);
    int to = (L.to/4)*4 + ((L.to%4) ^ (alongX ? 2 : 1));
    p->link = (PedLink){ to, PL_JAYWALK, L.node, L.arm };
    p->nwp = 4;
    p->wp[0] = a; p->wp[1] = P1; p->wp[2] = P2; p->wp[3] = CornerPos(to);
    p->s = 0;
    p->state = PS_WALK;
    return true;
}

static void PedStartLink(Ped *p, PedLink L)
{
    p->crossed = false; p->onRoad = false; p->jayWait = 0;
    if (MakeJaywalk(p, L)) return;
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

// 道路を渡れる隙間があるか: 近づいてくる車が 4 秒以内に渡る位置に来ない
static bool JayGapOK(const Ped *p)
{
    Vector3 mid = Vector3Lerp(p->wp[1], p->wp[2], 0.5f);
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (!OnRoad(o)) continue;
        Vector3 r = Vector3Subtract(mid, o->pos);
        float along = Vector3DotProduct(r, o->fwd), lat = fabsf(r.x*o->fwd.z - r.z*o->fwd.x);
        if (lat < 0.7f && along > -o->len*0.5f - 0.3f && along < LaneV(o)*4.0f + 0.8f) return false;
    }
    return true;
}

// 駐車場を出入りしている自車が行く手にいる（歩道を横切っている）
static bool EgoBlocksPed(const Ped *p)
{
    const Car *e = &cars[0];
    if (carCount == 0) return false;
    // 歩道を横切っている最中だけ（通路で待っている間・駐車場の奥にいる間は歩行者は止まらない）
    bool crossing = (e->mode == CM_LOT_IN) || (e->mode == CM_LOT_OUT && e->leg == 1 && !e->mergeWait);
    if (!crossing) return false;
    Vector3 ahead = Vector3Add(p->pos, Vector3Scale(p->fwd, 0.1f));
    Vector3 r = Vector3Subtract(ahead, e->pos);
    float lon = Vector3DotProduct(r, e->fwd), lat = fabsf(r.x*e->fwd.z - r.z*e->fwd.x);
    return fabsf(lon) < e->len*0.5f + 0.12f && lat < 0.24f;
}

static void UpdatePed(Ped *p, float dt)
{
    p->hold = false;
    float seg0 = Vector3Distance(p->wp[0], p->wp[1]);
    if (p->state == PS_WAIT) {
        // 横断歩道の手前で待つ: 歩行者信号が青で、横断歩道に車がいなければ渡る
        p->fwd = Vector3Normalize(Vector3Subtract(p->wp[2], p->wp[1]));
        if (PedCanStart(p->link.node, p->link.arm) && !CarInCrosswalk(p->link.node, p->link.arm)) p->state = PS_WALK;
    } else {
        if (p->link.type == PL_JAYWALK && !p->crossed && p->s >= seg0) {
            // 歩道の縁で左右を見て、隙間があれば渡り始める
            p->s = seg0; p->jayWait += dt;
            if (JayGapOK(p)) { p->crossed = true; jayCount++; }
            else p->hold = true;
        }
        if (!p->hold && EgoBlocksPed(p)) p->hold = true;
        if (!p->hold) {
            p->s += p->speed*dt;
            p->animTime += dt;
            if (p->s >= PolyLen(p)) {
                p->prev = p->corner;
                p->corner = p->link.to;
                PedChooseNext(p);
                seg0 = Vector3Distance(p->wp[0], p->wp[1]);
            }
        }
    }
    PedPose(p);
    if (p->link.type == PL_JAYWALK && !p->crossed && p->s >= seg0) p->fwd = Vector3Normalize(Vector3Subtract(p->wp[2], p->wp[1]));
    p->onRoad = p->link.type == PL_JAYWALK && p->crossed && p->s > seg0 - 0.02f && p->s < seg0 + Vector3Distance(p->wp[1], p->wp[2]) + 0.02f;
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

//----------------------------------------------------------------------------------
// 自車の行き先（駐車場）までの経路: 車線のグラフで最短経路（右折は少し遠回り扱い）
//----------------------------------------------------------------------------------
// start 車線の終わりから、各車線の始まりまでの距離 dist[] と、ひとつ前の車線 prev[]
static void LaneDijkstra(int start, float *dist, int *prev)
{
    bool done[LANES] = { 0 };
    for (int i = 0; i < LANES; i++) { dist[i] = 1e9f; prev[i] = -1; }
    int m = LaneTo(start), din = start%4;
    for (int d = 0; d < 4; d++) if (d != Opp(din) && hasDir[m][d]) {
        int l = m*4 + d;
        dist[l] = TurnLen(m, din, d) + (d == RightDir(din) ? 0.8f : 0); prev[l] = start;
    }
    for (;;) {
        int u = -1;
        for (int i = 0; i < LANES; i++) if (!done[i] && dist[i] < 1e8f && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0) break;
        done[u] = true;
        int mm = LaneTo(u), di = u%4;
        for (int d = 0; d < 4; d++) if (d != Opp(di) && hasDir[mm][d]) {
            int l = mm*4 + d;
            float nd = dist[u] + LANE_LEN + TurnLen(mm, di, d) + (d == RightDir(di) ? 0.8f : 0);
            if (nd < dist[l]) { dist[l] = nd; prev[l] = u; }
        }
    }
}

// route[from..] を行き先の駐車場の車線へ向かう経路で埋める
static void PlanEgoRoute(Car *c, int from)
{
    int lane = c->lane;
    for (int k = 0; k < from; k++) lane = LaneTo(lane)*4 + c->route[k];
    int goal = lots[goalLot].lane, chain[64], n = 0;
    if (!(lane == goal && (from > 0 || c->s < LotEntryS(goalSlot)))) {
        float dist[LANES]; int prev[LANES];
        LaneDijkstra(lane, dist, prev);
        for (int l = goal; l >= 0 && l != lane && n < 64; l = prev[l]) chain[n++] = l;
    }
    // chain は行き先から逆順。足りない分（行き先に着いたあと）は適当に埋める
    int k = from, cur = lane;
    for (int i = n - 1; i >= 0 && k < ROUTE_N; i--, k++) { c->route[k] = chain[i]%4; cur = chain[i]; }
    for (; k < ROUTE_N; k++) { c->route[k] = ChooseOut(LaneTo(cur), cur%4); cur = LaneTo(cur)*4 + c->route[k]; }
}

// 行き先の駐車場の入口までの道のり（タイル）
static float EgoGoalDist(const Car *c)
{
    int goal = lots[goalLot].lane;
    float sE = LotEntryS(goalSlot);
    if (c->mode == CM_PARKED || c->mode == CM_LOT_IN) return 0;
    float extra = 0, s = c->s;
    if (c->mode == CM_LOT_OUT) extra = (c->leg == 0 ? PathLen(&egoLeg[0]) - c->lotS + PathLen(&egoLeg[1]) : PathLen(&egoLeg[1]) - c->lotS);
    if (!c->onTurn && c->lane == goal && s <= sE) return extra + sE - s;
    float dist[LANES]; int prev[LANES];
    LaneDijkstra(c->lane, dist, prev);
    float head = c->onTurn ? -s : LANE_LEN - s;   // 交差点内なら dist[] に交差点の長さが入っているので、進んだ分を引く
    return extra + head + dist[goal] + sE;
}

// 経路のうち歩道にかかるあたりに歩行者がいるか
static bool DrivewayBusy(const Path *P, const Lot *L)
{
    for (int i = 0; i <= TURN_SAMPLES; i++) {
        float w = Vector3DotProduct(Vector3Subtract(P->pts[i], L->o), L->w);
        if (w < -0.25f || w > 0.12f) continue;
        for (int k = 0; k < pedCount; k++) if (Vector3Distance(peds[k].pos, P->pts[i]) < 0.42f) return true;
    }
    return false;
}

// 駐車場から車線へ出てよいか: 近づく車が 3.5 秒以内に合流点へ来ない、合流点のすぐ先に車がいない
static bool MergeClear(const Car *c, int lane, float sm)
{
    int n = lane/4, d = lane%4;
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == c || !OnRoad(o)) continue;
        float back = -1;   // o から合流点までの道のり（o が手前にいるとき）
        if (!o->onTurn && o->lane == lane) {
            float ahead = o->s - sm;
            if (ahead > -0.05f && ahead < o->len*0.5f + c->len*0.5f + 0.5f) return false;
            if (ahead <= -0.05f) back = -ahead;
        } else if (o->onTurn && LaneTo(o->lane) == n && o->route[0] == d) {
            back = sm + TurnLen(n, o->lane%4, d) - o->s;
        } else if (!o->onTurn && LaneTo(o->lane) == n && o->route[0] == d) {
            back = sm + TurnLen(n, o->lane%4, d) + LANE_LEN - o->s;
        }
        if (back >= 0 && back < o->v*3.5f + o->len*0.5f + c->len*0.5f + 0.5f) return false;
    }
    return true;
}

// 駐車場を出る: 行き先を決め、後退で通路へ → 前進で車線へ の 2 本の経路を作る
static void StartLotOut(Car *c)
{
    int cand[NLOT*2][2], nc = 0;
    for (int i = 0; i < lotCount; i++) if (i != egoLot)
        for (int k = 0; k < LOT_SLOTS; k++) if (EgoSlot(k) && lots[i].used[k] == SLOT_FREE) { cand[nc][0] = i; cand[nc][1] = k; nc++; }
    if (nc == 0) { c->holdTime = 0; return; }
    int r = Rnd()%nc;
    goalLot = cand[r][0]; goalSlot = cand[r][1];
    lots[goalLot].used[goalSlot] = SLOT_RESERVED;
    lots[egoLot].used[egoSlot] = SLOT_FREE;
    const Lot *L = &lots[egoLot];
    Vector3 S = SlotPos(L, egoSlot), A = LotPoint(L, LotAisleU(egoSlot), 0.2f);
    float sm = LotMergeS(egoSlot);
    BuildPath(&egoLeg[0], S, Vector3Negate(L->w), 0.35f, A, Vector3Negate(L->u), 0.35f, true);
    BuildPath(&egoLeg[1], A, L->u, 0.35f, LanePoint(L->lane, sm), L->u, 0.35f, false);
    c->mode = CM_LOT_OUT; c->leg = 0; c->lotS = 0; c->v = 0; c->mergeWait = false;
    c->lane = L->lane; c->s = sm; c->onTurn = false; c->committed = false; c->passIdx = -1;
    FillRoute(c, 0);
}

// 駐車場に入る（車線の s=LotEntryS から頭から入れる）
static void StartLotIn(Car *c)
{
    const Lot *L = &lots[goalLot];
    float sE = LotEntryS(goalSlot);
    BuildPath(&egoLeg[0], LanePoint(L->lane, sE), L->u, 0.45f, SlotPos(L, goalSlot), L->w, 0.45f, false);
    c->mode = CM_LOT_IN; c->leg = 0; c->lotS = 0; c->s = sE;
}

// 駐車場の中（出入りの経路の上）を動く
static void UpdateEgoLot(Car *c, float dt)
{
    if (c->mode == CM_PARKED) {
        c->v = 0; c->state = ST_PARKED;
        c->holdTime -= dt;
        if (c->holdTime <= 0) StartLotOut(c);
        return;
    }
    Path *P = &egoLeg[c->leg];
    float rem = PathLen(P) - c->lotS;
    if (c->mode == CM_LOT_OUT && c->leg == 1 && c->mergeWait) {
        // 通路で待つ: 歩道に人がいない・車線に隙間がある
        c->v = 0; c->state = ST_WAIT_MERGE;
        if (!DrivewayBusy(P, &lots[egoLot]) && MergeClear(c, c->lane, c->s)) c->mergeWait = false;
        else return;
    }
    {   // 歩道に人がいないことは動き出す前に確かめてある。動き出したあとは歩行者のほうが待つ
        float vmax = P->rev ? 0.22f : 0.38f;
        float vt = fminf(vmax, sqrtf(2*0.5f*fmaxf(rem, 0)) + 0.02f);
        c->v += Clamp(vt - c->v, -1.5f*dt, 0.6f*dt);
    }
    c->lotS += c->v*dt;
    c->state = c->mode == CM_LOT_IN ? ST_ENTER : ST_LEAVE;
    c->pos = PathPoint(P, fminf(c->lotS, PathLen(P)), &c->fwd);
    if (c->lotS < PathLen(P)) return;
    // 区間の終わり
    if (c->mode == CM_LOT_OUT && c->leg == 0) { c->leg = 1; c->lotS = 0; c->mergeWait = true; c->v = 0; return; }
    if (c->mode == CM_LOT_OUT) {
        c->mode = CM_ROAD; c->state = ST_CRUISE;
        c->s = LotMergeS(egoSlot); c->v = fmaxf(c->v, 0.3f);
        UpdateCarPose(c);
        return;
    }
    // 駐車完了 → しばらく止まってから次の駐車場へ
    c->mode = CM_PARKED; c->v = 0; c->state = ST_PARKED; c->holdTime = 4.0f;
    lots[goalLot].used[goalSlot] = SLOT_EGO;
    egoLot = goalLot; egoSlot = goalSlot;
    egoArrivals++;
}

// 車道を渡っている歩行者の手前までの距離（車の前端から）。いなければ 1e9
static float PedCrossGap(const Car *c, const Seg *segs, int ns)
{
    float best = 1e9f;
    for (int i = 0; i < pedCount; i++) {
        const Ped *p = &peds[i];
        if (!p->onRoad) continue;
        for (int k = 0; k < ns; k++) {
            if (segs[k].lane < 0) continue;
            int d = segs[k].lane%4;
            Vector3 r = Vector3Subtract(p->pos, LanePoint(segs[k].lane, 0));
            float sp = Vector3DotProduct(r, DIRV[d]), lat = Vector3DotProduct(r, LeftOf(d));
            if (sp < -0.1f || sp > LANE_LEN + 0.1f || lat > 0.45f || lat < -0.75f) continue;
            float along = segs[k].start + sp;
            // 歩行者が着く頃の自車の横位置（追い越しで中央に寄せているならその分）との横の差
            float myLat = (k == 0 || segs[k].lane == c->passLane) ? -PASS_SHIFT*PassProfile(c, sp, NULL) : 0;
            if (segs[k].lane != c->lane && c->passIdx >= 0 && segs[k].lane == c->passLane) {
                Car tmp = *c; tmp.lane = c->passLane; tmp.onTurn = false;   // この先の車線での寄せ量
                myLat = -PASS_SHIFT*PassProfile(&tmp, sp, NULL);
            }
            float rl = lat - myLat;
            float toward = Vector3DotProduct(p->fwd, LeftOf(d))*(rl > 0 ? -1 : 1);   // 自車の通る線へ近づく向きなら正
            if (fabsf(rl) > 0.28f && toward <= 0) continue;            // 通る線から離れていく
            if (fabsf(rl) > 0.8f) continue;
            if (along < 0) continue;
            float g = along - c->len*0.5f - 0.2f;
            if (g < best) best = g;
        }
    }
    return best;
}

// 路上駐車の車を追い越す区間（passLane 上の s）を決める。cs は自車の中心の passLane 上の位置
static void PassWindow(const Car *c, const Parked *P, float cs, float *A, float *B, float *C, float *D)
{
    // 寄せと戻しはできるだけ長くとって緩やかにする（車線が 3 タイルしかないので）
    *B = P->s - P->len*0.5f - c->len*0.5f - 0.03f;
    *A = fmaxf(cs, 0.02f);
    if (*B - *A < 0.25f) *A = *B - 0.25f;
    *C = P->s + P->len*0.5f + c->len*0.5f + 0.03f;
    *D = LANE_LEN - 0.45f;                       // 赤信号で止まる位置より手前で戻り終える
}

// 追い越し車が対向車線の車とぶつからなくなる位置（戻しの途中、寄せが 0.38 を切るところ）
static float PassClearS(const Car *p) { return p->passC + 0.15f*(p->passD - p->passC); }

// lane に入ろうとしている車にとって、反対車線で追い越し中の車が邪魔になるか
static bool PasserBlocks(int lane, const Car *self)
{
    int O = LaneTo(lane)*4 + Opp(lane%4);
    for (int i = 0; i < carCount; i++) {
        const Car *p = &cars[i];
        if (p == self || p->passIdx < 0 || p->passLane != O) continue;
        if (p->onTurn || (p->lane == O && p->s < PassClearS(p))) return true;   // 交差点内で O へ向かっている / 追い越し中
    }
    return false;
}

// 追い越しの間、対向車線が空いているか
static bool PassClear(const Car *c, const Seg *g, const Parked *P)
{
    int L = g->lane, d = L%4, m = LaneTo(L), O = m*4 + Opp(d);
    float cs = -g->start, A, B, C, D;
    PassWindow(c, P, cs, &A, &B, &C, &D);
    float T = (D - cs)/fminf(fmaxf(c->v, 0.4f), 0.6f) + 1.0f;   // 途中で減速することもあるので控えめに見積もる
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == c || !OnRoad(o)) continue;
        float front, rear;   // 対向車の前端・後端の passLane 上の位置（対向車は s が減る向きに走る）
        if (!o->onTurn && o->lane == O) { front = LANE_LEN - o->s - o->len*0.5f; rear = front + o->len; }
        else if (o->onTurn && LaneTo(o->lane) == m && o->route[0] == Opp(d)) { front = LANE_LEN + TurnLen(m, o->lane%4, Opp(d)) - o->s - o->len*0.5f; rear = 1e9f; }
        else if (!o->onTurn && LaneTo(o->lane) == m && o->route[0] == Opp(d) && o->lane%4 != d) { front = LANE_LEN + TurnLen(m, o->lane%4, Opp(d)) + LANE_LEN - o->s - o->len*0.5f; rear = 1e9f; }
        else continue;
        if (rear < A - 0.3f) continue;                                  // もうすれ違った
        // 寄せ 0.11 なら（斜めになっている間も）対向車とすれ違える。対向車が追い越し中のときだけ待つ
        if (!(o->passIdx >= 0 && o->passLane == O)) continue;
        if (front - LaneV(o)*T - 0.2f < D + 0.1f) return false;
    }
    // 追い越した先で止まることになりそうなら始めない（前の車が遅い・止まっている）
    for (int i = 0; i < carCount; i++) {
        const Car *o = &cars[i];
        if (o == c || !OnRoad(o) || o->onTurn || o->lane != L) continue;
        float orear = o->s - o->len*0.5f;
        if (o->s > P->s) return false;   // 駐車車両の先に車がいると、信号待ちの列で中央に寄ったまま止まりかねない
        (void)orear;
    }
    // 車道を渡っている歩行者がいる
    for (int i = 0; i < pedCount; i++) if (peds[i].onRoad) {
        Vector3 r = Vector3Subtract(peds[i].pos, LanePoint(L, 0));
        float sp = Vector3DotProduct(r, DIRV[d]);
        if (sp > A - 0.3f && sp < D + 0.5f && fabsf(Vector3DotProduct(r, LeftOf(d)) + 0.2f) < 0.6f) return false;
    }
    return true;
}

static void UpdateCar(Car *c, float dt)
{
    if (c->mode != CM_ROAD) { UpdateEgoLot(c, dt); return; }
    Seg segs[8];
    int ns = BuildSegs(c, segs, 8, 4.0f);

    // 先行車
    float gap = 1e9f, leadV = 0;
    c->leader = -1;
    for (int i = 0; i < carCount; i++) {
        Car *o = &cars[i];
        if (o == c || !OnRoad(o)) continue;
        int key = CarKey(o);
        for (int k = 0; k < ns; k++) {
            if (segs[k].key != key) continue;
            float d = segs[k].start + o->s;   // segs[0].start = -c->s
            if (d <= 0) continue;
            float g = d - (c->len + o->len)*0.5f;
            if (g < gap) { gap = g; leadV = LaneV(o); c->leader = i; }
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
                else if (PasserBlocks(m*4 + dout, c)) { stopGap = distToStop; state = ST_WAIT_PARKED; }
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

    if (!c->onTurn) {
        // 対向車線から路上駐車を追い越してきて中央にはみ出している車の手前で待つ
        // （交差点から入ってくる車は、停止線で PasserBlocks() により待たせる）
        int O = LaneTo(c->lane)*4 + Opp(c->lane%4);
        for (int i = 0; i < carCount; i++) {
            const Car *o = &cars[i];
            if (o == c || o->onTurn || o->lane != O || o->passIdx < 0 || o->passLane != O || o->s > PassClearS(o)) continue;
            float along = (LANE_LEN - o->s) - c->s;   // 自車から見た追い越し車の位置
            if (along < 0) continue;
            float g = (LANE_LEN - PassClearS(o)) - c->s - (c->len + o->len)*0.5f - 0.05f;
            if (g < stopGap) { stopGap = fmaxf(g, 0); state = ST_FOLLOW; }
        }
    }
    // 路上駐車の車: 対向車線が空いていれば中央へ寄せて追い越す。空いていなければ後ろで待つ
    if (c->passIdx >= 0) {
        bool ahead = false;   // 追い越す車線がまだこの先にある
        for (int k = 0; k < ns; k++) if (segs[k].lane == c->passLane) ahead = true;
        if (!ahead || (!c->onTurn && c->lane != c->passLane) || (!c->onTurn && c->lane == c->passLane && c->s > c->passD)) c->passIdx = -1;
    }
    for (int k = 0; k < ns; k++) {
        if (segs[k].lane < 0) continue;
        for (int j = 0; j < parkedCount; j++) {
            const Parked *P = &parked[j];
            if (P->lane != segs[k].lane || j == c->passIdx) continue;
            float gapR = segs[k].start + P->s - P->len*0.5f - c->len*0.5f;   // 自車の前端から駐車車両の後端まで
            if (gapR < -0.05f || gapR > 2.0f) continue;
            if (c->passIdx < 0 && gapR < 1.6f && (k == 0 || c->onTurn) && PassClear(c, &segs[k], P)) {
                c->passIdx = j; c->passLane = P->lane;
                PassWindow(c, P, -segs[k].start, &c->passA, &c->passB, &c->passC, &c->passD);
                continue;
            }
            // 後ろで待つ位置: なるべく 0.38 空けるが、車体が交差点にはみ出すなら 0.2 まで詰める
            float cs = -segs[k].start, rearP = P->s - P->len*0.5f;
            float stopC = fmaxf(rearP - PARK_WAIT_GAP - c->len*0.5f, c->len*0.5f + 0.02f);
            stopC = fminf(stopC, rearP - PARK_MIN_GAP - c->len*0.5f);
            float g = stopC - cs;
            if (g < stopGap) { stopGap = fmaxf(g, 0); state = ST_WAIT_PARKED; }
        }
    }
    if (c->passIdx >= 0 && !c->onTurn && c->lane == c->passLane && c->s > c->passA - 0.05f) {
        v0 = fminf(v0, 0.9f);
        if (state == ST_CRUISE || state == ST_FOLLOW) state = ST_PASS;
    }
    // 車道を渡っている歩行者（横断歩道のないところ）
    {
        float g = PedCrossGap(c, segs, ns);
        if (g < stopGap) { stopGap = fmaxf(g, 0); state = ST_YIELD_PED; }
    }
    // 自車: 行き先の駐車場の入口に近づいたら減速し、歩道に人がいなければ入る
    bool egoEnter = false;
    if (c == &cars[0] && !c->onTurn && c->lane == lots[goalLot].lane && c->s <= LotEntryS(goalSlot) + 0.02f) {
        float sE = LotEntryS(goalSlot), d = sE - c->s;
        v0 = fminf(v0, sqrtf(0.35f*0.35f + 2.0f*0.8f*fmaxf(d, 0)));
        Path tmp;
        const Lot *L = &lots[goalLot];
        BuildPath(&tmp, LanePoint(L->lane, sE), L->u, 0.45f, SlotPos(L, goalSlot), L->w, 0.45f, false);
        if (DrivewayBusy(&tmp, L)) { if (d < stopGap) { stopGap = fmaxf(d, 0); state = ST_YIELD_PED; } }
        else egoEnter = true;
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
    if (egoEnter && c->s >= LotEntryS(goalSlot)) { StartLotIn(c); c->pos = PathPoint(&egoLeg[0], 0, &c->fwd); return; }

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
        DrawShadedBox((Vector3){ 0, 0.06f, 0 }, 0.06f, 0.10f, 0.045f, b->wall, true);
        DrawShadedBox((Vector3){ 0, 0.135f, 0 }, 0.05f, 0.05f, 0.05f, (Color){ 240, 200, 170, 255 }, true);
        rlPopMatrix();
        return;
    }
    Model m = pedM[p->model];
    bool walking = (p->state == PS_WALK && !p->hold);
    int anim = walking ? pedWalkAnim : pedIdleAnim;
    if (anim >= 0 && anim < pedAnimCount) {
        float frame = fmodf(p->animTime*60.0f*(walking ? p->speed/PED_SPEED : 1.0f), (float)pedAnims[anim].keyframeCount);
        UpdateModelAnimation(m, pedAnims[anim], frame);
    }
    DrawModelEx(m, p->pos, (Vector3){ 0, 1, 0 }, yaw, (Vector3){ PED_SCALE, PED_SCALE, PED_SCALE }, WHITE);
}

static void DrawCarAt(int model, float len, Vector3 pos, Vector3 fwd, float camDist)
{
    const Car tmp = { .model = model, .len = len, .pos = pos, .fwd = fwd }, *c = &tmp;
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
static void DrawCarModel(const Car *c, float camDist) { DrawCarAt(c->model, c->len, c->pos, c->fwd, camDist); }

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
static void DrawBoxAt(int model, float len, Vector3 pos, Vector3 fwd, Color col)
{
    const Car tmp = { .model = model, .len = len, .pos = pos, .fwd = fwd }, *c = &tmp;
    float yaw = atan2f(c->fwd.x, c->fwd.z)*RAD2DEG;
    BoundingBox bb = GetModelBoundingBox(carM[c->model]);
    float w = (bb.max.x - bb.min.x)*CAR_SCALE + 0.04f, h = (bb.max.y - bb.min.y)*CAR_SCALE + 0.03f;
    rlPushMatrix();
    rlTranslatef(c->pos.x, c->pos.y, c->pos.z);
    rlRotatef(yaw, 0, 1, 0);
    DrawCubeWires((Vector3){ 0, h*0.5f, 0 }, w, h, c->len + 0.04f, col);
    rlPopMatrix();
}
static void DrawOrientedBox(const Car *c, Color col) { DrawBoxAt(c->model, c->len, c->pos, c->fwd, col); }

// 地面に平たい板（駐車場の舗装・白線）。中心 c、u 方向の長さ lu、w 方向の長さ lw
static void DrawFlat(Vector3 c, Vector3 u, float lu, float lw, float y, Color col)
{
    Vector3 w = { -u.z, 0, u.x };
    Vector3 a = Vector3Add(c, Vector3Add(Vector3Scale(u, -lu*0.5f), Vector3Scale(w, -lw*0.5f)));
    Vector3 b = Vector3Add(c, Vector3Add(Vector3Scale(u,  lu*0.5f), Vector3Scale(w, -lw*0.5f)));
    Vector3 d = Vector3Add(c, Vector3Add(Vector3Scale(u,  lu*0.5f), Vector3Scale(w,  lw*0.5f)));
    Vector3 e = Vector3Add(c, Vector3Add(Vector3Scale(u, -lu*0.5f), Vector3Scale(w,  lw*0.5f)));
    a.y = b.y = d.y = e.y = y;
    DrawTriangle3D(a, d, b, col); DrawTriangle3D(a, e, d, col);
    DrawTriangle3D(a, b, d, col); DrawTriangle3D(a, d, e, col);
}

// 駐車場: 舗装、区画の白線、入口の「P」の看板。highlight は自車の行き先のスペースを枠で示す
static void DrawLots(bool highlight)
{
    for (int i = 0; i < lotCount; i++) {
        const Lot *L = &lots[i];
        if (CullSphere(LotPoint(L, 0, 0.5f), 1.2f) < 0) continue;
        DrawFlat(LotPoint(L, 0, 0.5f), L->u, 2.0f, 1.0f, 0.004f, (Color){ 78, 80, 86, 255 });
        Color white = { 230, 230, 225, 255 };
        for (int k = 0; k <= LOT_SLOTS; k++) {
            float u = SLOT_U[0] - 0.165f + 0.33f*k;
            DrawFlat(LotPoint(L, u, 0.73f), L->u, 0.018f, 0.54f, 0.007f, white);
        }
        DrawFlat(LotPoint(L, 0, 0.45f), L->u, 1.98f, 0.018f, 0.007f, white);
        // 看板（青地に白の P）
        Vector3 post = LotPoint(L, 0.92f, 0.04f);
        DrawCube((Vector3){ post.x, 0.17f, post.z }, 0.02f, 0.34f, 0.02f, (Color){ 150, 150, 155, 255 });
        Vector3 bc = { post.x - L->w.x*0.015f, 0.38f, post.z - L->w.z*0.015f };
        bool alongX = fabsf(L->u.x) > 0.5f;
        DrawCube(bc, alongX ? 0.13f : 0.015f, 0.13f, alongX ? 0.015f : 0.13f, (Color){ 30, 90, 200, 255 });
        Vector3 f = Vector3Scale(L->w, -0.01f), r = L->u;   // 看板の表（道路側）
        Vector3 pc = Vector3Add(bc, f);
        Color pw = RAYWHITE;
        Vector3 v1 = Vector3Add(pc, Vector3Scale(r, -0.025f));
        DrawCube(v1, alongX ? 0.014f : 0.01f, 0.085f, alongX ? 0.01f : 0.014f, pw);                  // 縦棒
        Vector3 t1 = Vector3Add(pc, Vector3Scale(r, 0.0f)); t1.y += 0.035f;
        DrawCube(t1, alongX ? 0.05f : 0.01f, 0.013f, alongX ? 0.01f : 0.05f, pw);                    // 上
        Vector3 t2 = t1; t2.y -= 0.04f;
        DrawCube(t2, alongX ? 0.05f : 0.01f, 0.013f, alongX ? 0.01f : 0.05f, pw);                    // 中
        Vector3 t3 = Vector3Add(pc, Vector3Scale(r, 0.025f)); t3.y += 0.015f;
        DrawCube(t3, alongX ? 0.013f : 0.01f, 0.04f, alongX ? 0.01f : 0.013f, pw);                   // 右
        if (highlight && i == goalLot) {
            Vector3 g = SlotPos(L, goalSlot);
            DrawFlat(g, L->u, 0.3f, 0.56f, 0.01f, (Color){ 0, 230, 140, 120 });
        }
    }
}

// 向き付き矩形（地面上）どうしが重なるか（分離軸）
static bool BoxOverlap(Vector3 pa, Vector3 fa, float la, float wa, Vector3 pb, Vector3 fb, float lb, float wb)
{
    Vector3 ax[4] = { fa, { -fa.z, 0, fa.x }, fb, { -fb.z, 0, fb.x } };
    Vector3 d = Vector3Subtract(pb, pa);
    for (int k = 0; k < 4; k++) {
        Vector3 a = ax[k];
        float ra = la*0.5f*fabsf(Vector3DotProduct(fa, a)) + wa*0.5f*fabsf(fa.x*a.z - fa.z*a.x);
        float rb = lb*0.5f*fabsf(Vector3DotProduct(fb, a)) + wb*0.5f*fabsf(fb.x*a.z - fb.z*a.x);
        if (fabsf(Vector3DotProduct(d, a)) > ra + rb) return false;
    }
    return true;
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
    c.position = (Vector3){ ego->pos.x + f.x*ego->len*0.12f, 0.13f, ego->pos.z + f.z*ego->len*0.12f };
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
        if ((dbg & 128) && lotCount > 0) {    // 確認用: 駐車場 1 を真上から
            cam.target = LotPoint(&lots[0], 0, 0.3f);
            cam.position = Vector3Add(cam.target, (Vector3){ 0.01f, 4.0f, 0.6f });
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
    DrawLots(overlays);
    // 止まっている車（路上駐車・駐車場）
    for (int i = 0; i < parkedCount; i++) {
        const Parked *P = &parked[i];
        float cd = CullSphere(Vector3Add(P->pos, (Vector3){ 0, 0.12f, 0 }), P->len*0.6f);
        if (cd >= 0 && !(dbg & 4)) DrawCarAt(P->model, P->len, P->pos, P->fwd, cd);
        if (overlays && P->lane >= 0 && Vector3Distance(P->pos, ego->pos) < 3.5f)
            DrawBoxAt(P->model, P->len, P->pos, P->fwd, (i == ego->passIdx) ? (Color){ 255, 80, 255, 255 } : (Color){ 190, 120, 255, 255 });
    }

    if (overlays) {
    // 予定経路（駐車場の出入りの経路 → 車線 → 行き先の駐車場の入口 → スペース）
    Vector3 path[128];
    int np = 0;
    #define ADD_PATH(P_, s0_) for (float s_ = (s0_); s_ <= PathLen(P_) && np < 128; s_ += 0.08f) { Vector3 p_ = PathPoint((P_), s_, NULL); p_.y = 0.03f; path[np++] = p_; }
    if (ego->mode == CM_LOT_OUT) {
        if (ego->leg == 0) { ADD_PATH(&egoLeg[0], ego->lotS) ADD_PATH(&egoLeg[1], 0) }
        else ADD_PATH(&egoLeg[1], ego->lotS)
    } else if (ego->mode == CM_LOT_IN) ADD_PATH(&egoLeg[0], ego->lotS)
    if (ego->mode == CM_ROAD || ego->mode == CM_LOT_OUT) {
        int goal = lots[goalLot].lane;
        float sE = LotEntryS(goalSlot);
        bool reached = false;
        for (int k = 0; k < ns && np < 128 && !reached; k++) {
            float s0 = (k == 0) ? ego->s : 0, s1 = segs[k].len;
            if (segs[k].lane == goal) { s1 = sE; reached = true; }
            for (float s = s0; s <= s1 && np < 128; s += 0.12f) {
                Vector3 p = SegPoint(&segs[k], s, NULL); p.y = 0.03f;
                path[np++] = p;
            }
        }
        if (reached) {
            Path tmp;
            const Lot *L = &lots[goalLot];
            BuildPath(&tmp, LanePoint(L->lane, sE), L->u, 0.45f, SlotPos(L, goalSlot), L->w, 0.45f, false);
            ADD_PATH(&tmp, 0)
        }
    }
    #undef ADD_PATH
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
            DrawCubeWires((Vector3){ 0, 0.095f, 0 }, 0.1f, 0.2f, 0.08f, (Color){ 255, 150, 30, 255 });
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
    int node = (ego->onTurn || ego->mode != CM_ROAD) ? -1 : LaneTo(ego->lane), dir = ego->lane%4;
    const char *sig = "none";
    if (node >= 0 && degree[node] >= 3) sig = (const char *[]){ "green", "yellow", "red" }[SignalState(node, dir)];
    static char buf[512];
    snprintf(buf, sizeof buf,
        "{\"t\":%.2f,\"speed_kmh\":%.1f,\"state\":\"%s\",\"lead_gap_m\":%.1f,\"signal\":\"%s\",\"signal_dist_m\":%.1f,"
        "\"x_m\":%.2f,\"z_m\":%.2f,\"heading_deg\":%.1f,\"in_intersection\":%s,\"mode\":\"%s\",\"from_lot\":%d,\"goal_lot\":%d,\"goal_dist_m\":%.1f,\"arrivals\":%d}",
        simTime, ego->v*TILE_M*3.6f, STATE_NAME[ego->state], ego->leaderGap < 50 ? ego->leaderGap*TILE_M : -1.0f, sig,
        node >= 0 ? (LANE_LEN - ego->s)*TILE_M : -1.0f, ego->pos.x*TILE_M, ego->pos.z*TILE_M,
        atan2f(ego->fwd.x, -ego->fwd.z)*RAD2DEG, ego->onTurn ? "true" : "false",
        (const char *[]){ "road", "parked", "leaving_lot", "entering_lot" }[ego->mode], egoLot + 1, goalLot + 1, EgoGoalDist(ego)*TILE_M, egoArrivals);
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
    int egoNode = (ego->onTurn || ego->mode != CM_ROAD) ? -1 : LaneTo(ego->lane), egoDir = ego->lane%4;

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

    // 駐車場の番号
    for (int i = 0; i < lotCount; i++) {
        Vector3 lp = LotPoint(&lots[i], 0.92f, 0.04f); lp.y = 0.55f;
        if (!InFrontOfCam(lp) || Vector3Distance(lp, cam.position) > 25) continue;
        Vector2 sp = GetWorldToScreen(lp, cam);
        if (sp.x < 0 || sp.y < 0 || sp.x > screenW || sp.y > screenH) continue;
        const char *t = TextFormat("P%d", i + 1);
        Color bg = (i == goalLot && ego->mode != CM_PARKED) ? (Color){ 0, 170, 110, 230 } : (Color){ 30, 90, 200, 220 };
        DrawRectangle((int)sp.x - 12, (int)sp.y - 9, 24, 18, bg);
        DrawText(t, (int)sp.x - MeasureText(t, 14)/2, (int)sp.y - 7, 14, RAYWHITE);
    }

    // HUD
    DrawRectangle(10, 10, 290, 50, Fade(BLACK, 0.55f));
    DrawText("AUTONOMOUS CITY DEMO", 18, 16, 16, RAYWHITE);
    const char *rname = rlGetVersion() == RL_OPENGL_SOFTWARE ? "Software (rlsw)" : "WebGL";
    DrawText(TextFormat("%s  FPS %d  cars %d  peds %d", rname, GetFPS(), carCount, pedCount), 18, 38, 14, LIME);

    int py = screenH - 138;
    DrawRectangle(10, py, 320, 128, Fade(BLACK, 0.6f));
    if (lotCount >= 2) DrawText(ego->mode == CM_PARKED ? TextFormat("PARKED at P%d   (arrivals %d)", egoLot + 1, egoArrivals)
                                                   : TextFormat("MISSION: P%d -> P%d   %.0f m to go", egoLot + 1, goalLot + 1, EgoGoalDist(ego)*TILE_M),
                                18, py + 104, 14, (Color){ 120, 200, 255, 255 });
    DrawText("EGO VEHICLE", 18, py + 8, 14, (Color){ 0, 255, 140, 255 });
    const char *spd = TextFormat("%.0f km/h", ego->v*TILE_M*3.6f);
    DrawText(spd, 18, py + 26, 30, RAYWHITE);
    DrawText(STATE_NAME[ego->state], 18 + MeasureText(spd, 30) + 14, py + 36, 14, IsStopState(ego->state) ? (Color){ 255, 120, 80, 255 } : (Color){ 160, 230, 255, 255 });
    const char *gapText = (ego->leaderGap < 50) ? TextFormat("lead gap: %.1f m", ego->leaderGap*TILE_M) : "lead gap: --";
    DrawText(gapText, 18, py + 62, 14, LIGHTGRAY);
    DrawText(TextFormat("replans: %d", ego->replans), 200, py + 62, 14, LIGHTGRAY);
    if (egoNode >= 0 && degree[egoNode] >= 3) {
        int sg = SignalState(egoNode, egoDir);
        const char *sn[] = { "GREEN", "YELLOW", "RED" };
        Color sc[] = { { 40, 230, 160, 255 }, { 255, 200, 40, 255 }, { 255, 70, 70, 255 } };
        DrawText(TextFormat("next signal: %s  (%.0f m)", sn[sg], (LANE_LEN - ego->s)*TILE_M), 18, py + 82, 14, sc[sg]);
    } else DrawText(ego->mode != CM_ROAD ? "in parking lot" : ego->onTurn ? "in intersection" : "next: no signal", 18, py + 82, 14, LIGHTGRAY);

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
    BuildLots();
    BuildCity();
    BuildParked(Clamp(QueryParam(9, 8), 0, 12));
    jayProb = Clamp(QueryParam(10, 25), 0, 100)/100.0f;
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
        int overlaps = 0, maxStuck = 0, pedHits = 0, pedCrossings = 0, pedMaxWait = 0, boxHits = 0, parkHits = 0, passes = 0, egoMaxStuck = 0;
        float jayMaxWait = 0, egoStuck = 0;
        int lastPass[MAX_CARS];
        for (int i = 0; i < carCount; i++) lastPass[i] = -1;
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
                if (cars[i].mode == CM_PARKED) continue;
                Vector3 r = Vector3Subtract(peds[k].pos, cars[i].pos);
                float lon = Vector3DotProduct(r, cars[i].fwd), lat = fabsf(r.x*cars[i].fwd.z - r.z*cars[i].fwd.x);
                if (fabsf(lon) < cars[i].len*0.5f && lat < 0.12f) {
                    static float lastPh[MAX_PEDS][MAX_CARS];
                    bool fresh = simTime - lastPh[k][i] > 1.0f;
                    lastPh[k][i] = simTime;
                    if (!fresh) continue;
                    if (pedHits < 8) printf("ped hit t=%.1f ped %d (link %d node %d arm %d st %d hold %d crossed %d onRoad %d s %.2f pos %.2f,%.2f) car %d (lane %d turn %d s %.2f out %d st %s mode %d pos %.2f,%.2f v %.2f)\n", simTime, k, peds[k].link.type, peds[k].link.node, peds[k].link.arm, peds[k].state, peds[k].hold, peds[k].crossed, peds[k].onRoad, peds[k].s, peds[k].pos.x, peds[k].pos.z, i, cars[i].lane, cars[i].onTurn, cars[i].s, cars[i].route[0], STATE_NAME[cars[i].state], cars[i].mode, cars[i].pos.x, cars[i].pos.z, cars[i].v);
                    pedHits++;
                }
            }
            { const char *tr = getenv("TRACE"); if (tr) { int ta, tb; float t0; sscanf(tr, "%f,%d,%d", &t0, &ta, &tb);
                if (simTime > t0 - 6 && simTime < t0 + 0.2f && f%15 == 0) for (int q = 0; q < 2; q++) { const Car *o = &cars[q ? tb : ta];
                    printf("  t=%.2f #%d lane %d turn %d s %.2f v %.2f st %s pass %d A %.2f B %.2f C %.2f D %.2f pos %.2f,%.2f\n", simTime, q ? tb : ta, o->lane, o->onTurn, o->s, o->v, STATE_NAME[o->state], o->passIdx, o->passA, o->passB, o->passC, o->passD, o->pos.x, o->pos.z); } } }
            for (int k = 0; k < pedCount; k++) if (peds[k].jayWait > jayMaxWait) jayMaxWait = peds[k].jayWait;
            egoStuck = (cars[0].v < 0.01f && cars[0].mode != CM_PARKED) ? egoStuck + dt : 0;
            if (egoStuck > egoMaxStuck) egoMaxStuck = (int)egoStuck;
            // 車体の矩形（少し小さめ）どうしの重なり: 走っている車どうし、走っている車と止まっている車
            for (int i = 0; i < carCount; i++) {
                if (cars[i].passIdx >= 0 && cars[i].passIdx != lastPass[i]) passes++;
                lastPass[i] = cars[i].passIdx;
                if (cars[i].mode == CM_PARKED) continue;
                for (int j = i + 1; j < carCount; j++) if (cars[j].mode != CM_PARKED &&
                    BoxOverlap(cars[i].pos, cars[i].fwd, cars[i].len*0.9f, CAR_BOX_W, cars[j].pos, cars[j].fwd, cars[j].len*0.9f, CAR_BOX_W)) {
                    static float lastBox[MAX_CARS][MAX_CARS];
                    bool fresh = simTime - lastBox[i][j] > 1.0f;
                    lastBox[i][j] = simTime;
                    if (!fresh) continue;
                    if (boxHits < 12) printf("box t=%.1f #%d(lane %d turn %d s %.2f st %s pass %d mode %d) #%d(lane %d turn %d s %.2f st %s pass %d mode %d)\n", simTime, i, cars[i].lane, cars[i].onTurn, cars[i].s, STATE_NAME[cars[i].state], cars[i].passIdx, cars[i].mode, j, cars[j].lane, cars[j].onTurn, cars[j].s, STATE_NAME[cars[j].state], cars[j].passIdx, cars[j].mode);
                    boxHits++;
                }
                for (int j = 0; j < parkedCount; j++) if (BoxOverlap(cars[i].pos, cars[i].fwd, cars[i].len*0.9f, CAR_BOX_W, parked[j].pos, parked[j].fwd, parked[j].len*0.9f, CAR_BOX_W)) {
                    static float lastPk[MAX_CARS][MAX_PARKED];
                    bool fresh = simTime - lastPk[i][j] > 1.0f;
                    lastPk[i][j] = simTime;
                    if (!fresh) continue;
                    if (parkHits < 10) printf("park hit t=%.1f #%d(lane %d turn %d s %.2f st %s mode %d) parked %d(lane %d s %.2f)\n", simTime, i, cars[i].lane, cars[i].onTurn, cars[i].s, STATE_NAME[cars[i].state], cars[i].mode, j, parked[j].lane, parked[j].s);
                    parkHits++;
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
                int st[ST_COUNT] = { 0 };
                for (int i = 0; i < carCount; i++) st[cars[i].state]++;
                printf("t=%5.0fs passed=%ld  cruise %d follow %d red %d yield %d yieldped %d blocked %d waitpark %d pass %d | ego %s arrivals %d\n", simTime, passed, st[0], st[1], st[2], st[4], st[5], st[6], st[ST_WAIT_PARKED], st[ST_PASS], STATE_NAME[cars[0].state], egoArrivals);
            }
        }
        float avgV = 0;
        for (int i = 0; i < carCount; i++) avgV += cars[i].v/carCount;
        for (int i = 0; i < carCount; i++) if (stuck[i] > 60) printf("stuck #%d %.0fs state %s lane %d(to node %d) turn %d s %.2f route %d leader %d gap %.2f\n", i, stuck[i], STATE_NAME[cars[i].state], cars[i].lane, LaneTo(cars[i].lane), cars[i].onTurn, cars[i].s, cars[i].route[0], cars[i].leader, cars[i].leaderGap);
        printf("done: overlaps=%d box=%d parked-hits=%d  max stuck=%ds  lane changes=%ld  avg v=%.0f km/h  ped hits=%d crossings=%d max ped wait=%ds\n", overlaps, boxHits, parkHits, maxStuck, passed, avgV*TILE_M*3.6f, pedHits, pedCrossings, pedMaxWait);
        printf("      lots=%d parked=%d passes=%d  jaywalks=%d max jay wait=%.0fs  ego arrivals=%d ego max stuck=%ds\n", lotCount, parkedCount, passes, jayCount, jayMaxWait, egoArrivals, egoMaxStuck);
    }
#elif defined(BENCH)
    // ネイティブ計測用: カメラごとに 30 フレームの平均時間。SIMT=秒 で先にその時間だけ走らせてから
    {
        const char *st = getenv("SIMT");
        float T = st ? (float)atof(st) : 0;
        for (float t = 0; t < T; t += 1.0f/60) {
            simTime += 1.0f/60;
            for (int i = 0; i < carCount; i++) UpdateCar(&cars[i], 1.0f/60);
            for (int i = 0; i < pedCount; i++) UpdatePed(&peds[i], 1.0f/60);
        }
    }
    for (int m = 0; m < CAM_COUNT; m++) {
        camMode = m;
        for (int i = 0; i < 5; i++) UpdateDrawFrame();
        double t0 = GetTime();
        for (int i = 0; i < 30; i++) UpdateDrawFrame();
        printf("cam %-5s dbg %d : %.1f ms/frame\n", CAM_NAME[m], dbg, (GetTime() - t0)/30*1000);
        Image shot = LoadImageFromScreen();
        if (rlGetVersion() == RL_OPENGL_SOFTWARE) ImageFlipVertical(&shot);   // rlsw は元から上の行から
        ExportImage(shot, TextFormat("build/bench_%d.png", m));
        UnloadImage(shot);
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
