// Libelula.cpp
// Módulo de vuelo para Orbiter 2024 (SDK incluido en Orbitersdk.rar).
// Compilar: Visual Studio 2022, C++17, x64, Release.
// Enlazar: Orbitersdk.lib
// Salida: Libelula.dll -> Orbiter\Modules\Libelula.dll
// Requiere: Libelula.cfg en Orbiter\Config\ y Libelula.msh en Orbiter\Meshes\

#define STRICT
#define ORBITER_MODULE
#include "orbitersdk.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

const double PI          = 3.14159265358979;
const double G0          = 9.81;       // m/s2
const double ENG_MAX     = 30000.0;    // N por propulsor lateral
const double ATT_MAX     = 1500.0;     // N por propulsor de actitud
const double ISP         = 3000.0;     // s
const double VDESC_MAX   = 4.0;        // m/s, descenso a gran altura
const double VDESC_FINAL = 0.4;        // m/s, velocidad de contacto
const double BRAKE_ALT   = 60.0;       // m, desde aquí se frena el descenso
const double VCLIMB_MAX  = 4.0;        // m/s, ascenso máximo
const double TAKEOFF_ALT = 100.0;      // m, altura objetivo de despegue
const double KV          = 0.8;        // ganancia de velocidad vertical
const double KP_ATT      = 2.0;        // ganancia proporcional de actitud
const double KD_ATT      = 6.0;        // ganancia derivativa (amortiguamiento)

enum RscMode { RSC_OFF = 0, RSC_LIN, RSC_ROT };
enum ApMode  { AP_OFF = 0, AP_KILLROT, AP_PROGRADE, AP_RETROGRADE, AP_NORMAL,
               AP_ANTINORMAL, AP_HOLDALT, AP_LAND, AP_TAKEOFF };

const char* RSC_NAME[] = { "OFF", "LIN", "ROT" };
const char* AP_NAME[]  = { "OFF", "KILL ROT", "PROGRADE", "RETROGRADE", "NORMAL",
                           "ANTINORMAL", "HOLD ALT", "LAND", "TAKE OFF" };

inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline double wrapPi(double a) {
    while (a >  PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}
inline VECTOR3 nrm(const VECTOR3& v) {
    double l = sqrt(dotp(v, v));
    return l > 1e-9 ? v * (1.0 / l) : VECTOR3(0, 0, 0);
}

} // namespace

// ============================================================
//  Clase de la nave
// ============================================================
class Libelula : public VESSEL2 {
public:
    Libelula(OBJHANDLE hObj, int fmodel) : VESSEL2(hObj, fmodel) {}

    // Estado público (lo leen los MFD)
    RscMode rsc = RSC_OFF;
    ApMode  ap  = AP_OFF;
    bool    autoPanel = false;
    double  tgtBankDeg = 0, tgtHeadingDeg = 0, tgtPitchDeg = 0, tgtVel = 0;
    int     panelField = 0;              // 0 bank, 1 heading, 2 pitch, 3 velocity
    double  holdAlt = 0;
    double  altitude = 0, vsp = 0, airspeed = 0;
    double  engAngle = 0;                // 0 = vertical, PI/2 = adelante
    double  engL = 0, engR = 0;          // niveles finales 0..1

    void clbkSetClassCaps(FILEHANDLE cfg) override;
    void clbkPreStep(double simt, double simdt, double mjd) override;
    int  clbkConsumeBufferedKey(DWORD key, bool down, char* kstate) override;
    void clbkDrawHUD(int mode, const HUDPAINTSPEC* hps, HDC hDC) override;

private:
    PROPELLANT_HANDLE ph = nullptr;
    THRUSTER_HANDLE thEng[2] = { nullptr, nullptr };   // 0 izquierdo, 1 derecho
    // thAtt: 0 cabeceo arriba, 1 cabeceo abajo, 2 guiñada izquierda, 3 guiñada derecha
    THRUSTER_HANDLE thAtt[4] = { nullptr, nullptr, nullptr, nullptr };

    double prevAlt = 0;
    bool   prevAltValid = false;

    // Entradas del joystick simuladas con teclado
    double joyPitch = 0, joyYaw = 0, joyRoll = 0, joyThr = 0;

    // Comandos de motor calculados en cada paso
    double engBase = 0, engRoll = 0;

    THRUSTER_HANDLE mk(double x, double y, double z, double dx, double dy, double dz, double maxth) {
        VECTOR3 p(x, y, z), d(dx, dy, dz);
        return CreateThruster(p, d, maxth, ph, ISP);
    }

    void setTilt(double a) {
        engAngle = a;
        VECTOR3 d(0, cos(a), sin(a));
        SetThrusterDir(thEng[0], d);
        SetThrusterDir(thEng[1], d);
    }

    void applyEngines() {
        engL = clampd(engBase + engRoll, 0, 1);
        engR = clampd(engBase - engRoll, 0, 1);
        SetThrusterLevel(thEng[0], engL);
        SetThrusterLevel(thEng[1], engR);
    }

    // up, yaw en -1..1 (positivo = cabeceo arriba / guiñada derecha)
    void applyAttitude(double up, double yaw) {
        up  = clampd(up, -1, 1);
        yaw = clampd(yaw, -1, 1);
        SetThrusterLevel(thAtt[0], clampd( up, 0, 1));
        SetThrusterLevel(thAtt[1], clampd(-up, 0, 1));
        SetThrusterLevel(thAtt[2], clampd(-yaw, 0, 1));
        SetThrusterLevel(thAtt[3], clampd( yaw, 0, 1));
    }

    // t: dirección deseada en ejes de la nave; w: velocidad angular en ejes de la nave
    void attitudeToward(const VECTOR3& t, const VECTOR3& w) {
        applyAttitude(KP_ATT * t.y - KD_ATT * w.x,
                      KP_ATT * t.x - KD_ATT * w.y);
    }

    void updateTelemetry(double simdt) {
        double alt = GetAltitude();
        altitude = alt;
        if (prevAltValid && simdt > 0) vsp = (alt - prevAlt) / simdt;
        prevAlt = alt;
        prevAltValid = true;
        airspeed = GetAirspeed();
    }

    // Sustentación con los propulsores verticales para fijar la velocidad vertical
    void controlVertical(double vdes) {
        double F = GetMass() * (G0 + KV * (vdes - vsp));
        engBase = clampd(F / (2 * ENG_MAX), 0, 1);
    }

    // Empuje hacia adelante para fijar la velocidad
    void controlSpeed(double vt) {
        double F = GetMass() * 0.25 * (vt - airspeed);
        engBase = clampd(F / (2 * ENG_MAX), 0, 1);
    }

    // Dirección de referencia del modo de piloto automático, en ejes globales
    bool targetDirectionGlobal(ApMode m, VECTOR3& dG) {
        OBJHANDLE ref = GetGravityRef();
        VECTOR3 v, p;
        GetRelativeVel(ref, v);
        GetRelativePos(ref, p);
        VECTOR3 vn = nrm(v);
        switch (m) {
        case AP_PROGRADE:   dG =  vn; return true;
        case AP_RETROGRADE: dG = -vn; return true;
        case AP_NORMAL:     dG =  nrm(crossp(p, v)); return true;
        case AP_ANTINORMAL: dG = -nrm(crossp(p, v)); return true;
        default: return false;
        }
    }

    // Cabeceo, alabeo y rumbo respecto al horizonte local
    void attitudeAngles(double& pitch, double& bank, double& heading) {
        OBJHANDLE ref = GetGravityRef();
        VECTOR3 p;
        GetRelativePos(ref, p);
        VECTOR3 up = nrm(p);
        MATRIX3 R;
        GetRotationMatrix(R);
        VECTOR3 fwd = mul(R, VECTOR3(0, 0, 1));
        VECTOR3 rgt = mul(R, VECTOR3(1, 0, 0));
        pitch = asin(clampd(dotp(fwd, up), -1, 1));
        bank  = asin(clampd(dotp(rgt, up), -1, 1));
        // Rumbo respecto a una referencia global fija (+Y proyectado sobre el horizonte)
        VECTOR3 north = nrm(VECTOR3(0, 1, 0) - up * dotp(VECTOR3(0, 1, 0), up));
        VECTOR3 east  = crossp(north, up);
        VECTOR3 fh    = nrm(fwd - up * dotp(fwd, up));
        heading = atan2(dotp(fh, east), dotp(fh, north));
    }

    void toggleAp(ApMode m) {
        ap = (ap == m) ? AP_OFF : m;
        if (m == AP_HOLDALT) holdAlt = altitude;
    }
};

// ============================================================
//  Configuración de la nave
// ============================================================
void Libelula::clbkSetClassCaps(FILEHANDLE) {
    SetSize(10.0);
    SetEmptyMass(3800.0);
    VECTOR3 pmi(26000, 24000, 9000);
    SetPMI(pmi);
    VECTOR3 cs(3.5, 14.0, 3.5);
    SetCrossSections(cs);

    ph = CreatePropellantResource(2000.0);

    // Propulsores laterales orientables. Empiezan en vertical.
    thEng[0] = mk(-5.0, 0.0, 0.2,  0, 1, 0, ENG_MAX);
    thEng[1] = mk( 5.0, 0.0, 0.2,  0, 1, 0, ENG_MAX);

    // Actitud: morro y cola
    thAtt[0] = mk(0, 0,  4.0,  0, 1, 0, ATT_MAX);
    thAtt[1] = mk(0, 0, -4.5,  0, 1, 0, ATT_MAX);
    thAtt[2] = mk(0, 0,  4.0, -1, 0, 0, ATT_MAX);
    thAtt[3] = mk(0, 0,  4.0,  1, 0, 0, ATT_MAX);

    setTilt(0);
}

// ============================================================
//  Ciclo de simulación
// ============================================================
void Libelula::clbkPreStep(double, double simdt, double) {
    updateTelemetry(simdt);

    MATRIX3 R;
    GetRotationMatrix(R);
    VECTOR3 wg;
    GetAngularVel(wg);
    VECTOR3 w = tmul(R, wg);           // velocidad angular en ejes de la nave

    // Valores por defecto en cada paso
    engBase = 0;
    engRoll = 0;
    applyAttitude(0, 0);
    setTilt(0);
    VECTOR3 level(0, 0, 1);            // nariz al horizonte

    switch (ap) {
    case AP_KILLROT:
        applyAttitude(-KD_ATT * w.x, -KD_ATT * w.y);
        engRoll = clampd(-0.5 * w.z, -1, 1);
        break;

    case AP_PROGRADE:
    case AP_RETROGRADE:
    case AP_NORMAL:
    case AP_ANTINORMAL: {
        VECTOR3 dG;
        if (targetDirectionGlobal(ap, dG)) {
            VECTOR3 t = tmul(R, dG);
            attitudeToward(t, w);
        }
        engRoll = clampd(-0.5 * w.z, -1, 1);
        setTilt(PI / 2);               // propulsores hacia adelante
        if (autoPanel) controlSpeed(tgtVel);
        break;
    }

    case AP_HOLDALT:
        controlVertical(clampd(0.2 * (holdAlt - altitude), -4, 4));
        attitudeToward(level, w);
        break;

    case AP_LAND: {
        double vdes;
        if (altitude > BRAKE_ALT)
            vdes = -VDESC_MAX;
        else
            vdes = -clampd(VDESC_MAX * altitude / BRAKE_ALT, VDESC_FINAL, VDESC_MAX);
        controlVertical(vdes);
        attitudeToward(level, w);
        if (altitude < 0.5 && fabs(vsp) < 0.2) {   // contacto: apagar y salir del modo
            ap = AP_OFF;
            engBase = 0;
        }
        break;
    }

    case AP_TAKEOFF: {
        double vdes = clampd(0.2 * (TAKEOFF_ALT - altitude), 0.5, VCLIMB_MAX);
        controlVertical(vdes);
        attitudeToward(level, w);
        if (altitude >= TAKEOFF_ALT - 1.0) {       // altura alcanzada: mantener
            ap = AP_HOLDALT;
            holdAlt = altitude;
        }
        break;
    }

    case AP_OFF:
    default:
        if (autoPanel) {
            // Panel Automático: la potencia y la actitud siguen los objetivos
            double pitch, bank, heading;
            attitudeAngles(pitch, bank, heading);
            double ePitch = tgtPitchDeg * PI / 180.0 - pitch;
            double eHead  = wrapPi(tgtHeadingDeg * PI / 180.0 - heading);
            double eBank  = tgtBankDeg * PI / 180.0 - bank;
            applyAttitude(KP_ATT * ePitch - KD_ATT * w.x,
                          KP_ATT * eHead  - KD_ATT * w.y);
            engRoll = clampd(KP_ATT * eBank - KD_ATT * w.z, -1, 1);
            setTilt(PI / 2);
            controlSpeed(tgtVel);
        } else if (rsc == RSC_LIN) {
            // Joystick como vector de empuje: inclina los propulsores y regula potencia
            setTilt(clampd(joyPitch, 0, 1) * PI / 2);
            engBase = clampd(joyThr, 0, 1);
        } else if (rsc == RSC_ROT) {
            // Joystick como control de actitud con los reactores
            applyAttitude(joyPitch, joyYaw);
            engBase = clampd(joyThr, 0, 1);
            engRoll = clampd(joyRoll * 0.5, -1, 1);
        }
        break;
    }

    applyEngines();
}

// ============================================================
//  Teclado (simula el joystick y los botones de los paneles)
// ============================================================
int Libelula::clbkConsumeBufferedKey(DWORD key, bool down, char*) {
    if (!down) {
        switch (key) {
        case OAPI_KEY_UP:
        case OAPI_KEY_DOWN:    joyPitch = 0; return 1;
        case OAPI_KEY_LEFT:
        case OAPI_KEY_RIGHT:   joyYaw = 0;   return 1;
        case OAPI_KEY_Q:
        case OAPI_KEY_E:       joyRoll = 0;  return 1;
        case OAPI_KEY_W:
        case OAPI_KEY_S:       joyThr = 0;   return 1;
        default: return 0;
        }
    }

    switch (key) {
    // Joystick simulado
    case OAPI_KEY_UP:    joyPitch =  1; return 1;
    case OAPI_KEY_DOWN:  joyPitch = -1; return 1;
    case OAPI_KEY_LEFT:  joyYaw   = -1; return 1;
    case OAPI_KEY_RIGHT: joyYaw   =  1; return 1;
    case OAPI_KEY_Q:     joyRoll  = -1; return 1;
    case OAPI_KEY_E:     joyRoll  =  1; return 1;
    case OAPI_KEY_W:     joyThr   =  1; return 1;
    case OAPI_KEY_S:     joyThr   = -1; return 1;

    // Selector RSC
    case OAPI_KEY_R:
        rsc = (RscMode)((rsc + 1) % 3);
        return 1;

    // Modos de piloto automático
    case OAPI_KEY_K: toggleAp(AP_KILLROT);    return 1;
    case OAPI_KEY_P: toggleAp(AP_PROGRADE);   return 1;
    case OAPI_KEY_O: toggleAp(AP_RETROGRADE); return 1;
    case OAPI_KEY_N: toggleAp(AP_NORMAL);     return 1;
    case OAPI_KEY_M: toggleAp(AP_ANTINORMAL); return 1;
    case OAPI_KEY_H: toggleAp(AP_HOLDALT);    return 1;
    case OAPI_KEY_L: toggleAp(AP_LAND);       return 1;
    case OAPI_KEY_T: toggleAp(AP_TAKEOFF);    return 1;
    case OAPI_KEY_Z: ap = AP_OFF;             return 1;

    // Panel Automático
    case OAPI_KEY_U: autoPanel = !autoPanel;  return 1;
    case OAPI_KEY_F1: panelField = 0; return 1;   // Bank
    case OAPI_KEY_F2: panelField = 1; return 1;   // Heading
    case OAPI_KEY_F3: panelField = 2; return 1;   // Pitch
    case OAPI_KEY_F4: panelField = 3; return 1;   // Velocity
    case OAPI_KEY_EQUALS:
    case OAPI_KEY_ADD:
        if (panelField == 0) tgtBankDeg   += 1;
        if (panelField == 1) tgtHeadingDeg = fmod(tgtHeadingDeg + 5, 360.0);
        if (panelField == 2) tgtPitchDeg  += 1;
        if (panelField == 3) tgtVel       += 5;
        return 1;
    case OAPI_KEY_MINUS:
    case OAPI_KEY_SUBTRACT:
        if (panelField == 0) tgtBankDeg   -= 1;
        if (panelField == 1) tgtHeadingDeg = fmod(tgtHeadingDeg - 5 + 360.0, 360.0);
        if (panelField == 2) tgtPitchDeg  -= 1;
        if (panelField == 3) tgtVel       -= 5;
        return 1;
    default:
        return 0;
    }
}

// ============================================================
//  HUD
// ============================================================
void Libelula::clbkDrawHUD(int mode, const HUDPAINTSPEC* hps, HDC hDC) {
    VESSEL2::clbkDrawHUD(mode, hps, hDC);

    static HFONT hFont = nullptr;
    if (!hFont) {
        hFont = CreateFontA(34, 0, 0, 0, FW_BOLD, FALSE, FALSE, FALSE,
                            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                            ANTIALIASED_QUALITY, FIXED_PITCH, "Consolas");
    }
    HFONT old = (HFONT)SelectObject(hDC, hFont);
    SetBkMode(hDC, TRANSPARENT);
    SetTextColor(hDC, RGB(0, 255, 90));

    char buf[160];
    int x = hps->W / 12;
    int y = hps->H / 8;
    const int dy = 44;

    sprintf_s(buf, "ALT  %9.1f m", altitude);
    TextOutA(hDC, x, y, buf, (int)strlen(buf)); y += dy;
    sprintf_s(buf, "VS   %9.2f m/s", vsp);
    TextOutA(hDC, x, y, buf, (int)strlen(buf)); y += dy;
    sprintf_s(buf, "IAS  %9.1f m/s", airspeed);
    TextOutA(hDC, x, y, buf, (int)strlen(buf)); y += dy;
    sprintf_s(buf, "RSC  %s     AP  %s", RSC_NAME[rsc], AP_NAME[ap]);
    TextOutA(hDC, x, y, buf, (int)strlen(buf)); y += dy;
    sprintf_s(buf, "TILT %5.1f deg   PWR %3.0f%% / %3.0f%%",
              engAngle * 180.0 / PI, engL * 100, engR * 100);
    TextOutA(hDC, x, y, buf, (int)strlen(buf)); y += dy;

    if (autoPanel) {
        sprintf_s(buf, "AUTO  BANK %+5.1f  HDG %5.1f  PITCH %+5.1f  VEL %5.1f",
                  tgtBankDeg, tgtHeadingDeg, tgtPitchDeg, tgtVel);
        TextOutA(hDC, x, y, buf, (int)strlen(buf));
    }

    SelectObject(hDC, old);
}

// ============================================================
//  MFD: tres páginas (Estado, Automático, Potencia)
// ============================================================
class LibelulaMFD : public MFD2 {
public:
    LibelulaMFD(DWORD w, DWORD h, VESSEL* v, int page)
        : MFD2(w, h, v), page(page), lv(static_cast<Libelula*>(v)) {}

    bool Update(oapi::Sketchpad* skp) override {
        char buf[128];
        int y = 10;
        const int dy = 18;
        auto line = [&](const char* s) { skp->Text(10, y, s, (int)strlen(s)); y += dy; };

        if (page == 0) {
            line("LIBELULA - ESTADO");
            sprintf_s(buf, "ALT %.1f m", lv->altitude);   line(buf);
            sprintf_s(buf, "VS  %.2f m/s", lv->vsp);      line(buf);
            sprintf_s(buf, "IAS %.1f m/s", lv->airspeed); line(buf);
            sprintf_s(buf, "RSC %s", RSC_NAME[lv->rsc]);  line(buf);
            sprintf_s(buf, "AP  %s", AP_NAME[lv->ap]);    line(buf);
        } else if (page == 1) {
            line("LIBELULA - AUTOMATICO");
            sprintf_s(buf, "%s BANK  %+.1f deg", lv->panelField == 0 ? ">" : " ", lv->tgtBankDeg);    line(buf);
            sprintf_s(buf, "%s HDG   %.1f deg",  lv->panelField == 1 ? ">" : " ", lv->tgtHeadingDeg); line(buf);
            sprintf_s(buf, "%s PITCH %+.1f deg", lv->panelField == 2 ? ">" : " ", lv->tgtPitchDeg);   line(buf);
            sprintf_s(buf, "%s VEL   %.1f m/s",  lv->panelField == 3 ? ">" : " ", lv->tgtVel);        line(buf);
            sprintf_s(buf, "PANEL %s", lv->autoPanel ? "ON" : "OFF"); line(buf);
            line("F1-F4 campo   = / - ajustar   U panel");
        } else {
            line("LIBELULA - POTENCIA");
            sprintf_s(buf, "IZQ %.0f %%", lv->engL * 100);         line(buf);
            sprintf_s(buf, "DER %.0f %%", lv->engR * 100);         line(buf);
            sprintf_s(buf, "TILT %.1f deg", lv->engAngle * 180.0 / PI); line(buf);
        }
        return true;
    }

private:
    int page;
    Libelula* lv;
};

template <int P>
OAPI_MSGTYPE MfdMsgProc(UINT msg, UINT, WPARAM wparam, LPARAM lparam) {
    if (msg == OAPI_MSG_MFD_OPENED)
        return (OAPI_MSGTYPE)(new LibelulaMFD(LOWORD(wparam), HIWORD(wparam), (VESSEL*)lparam, P));
    return 0;
}

// ============================================================
//  Puntos de entrada del módulo
// ============================================================
static int mfdId[3] = { -1, -1, -1 };

DLLCLBK void InitModule(HINSTANCE) {
    static char n0[] = "Libelula Estado";
    static char n1[] = "Libelula Automatico";
    static char n2[] = "Libelula Potencia";
    MFDMODESPECEX spec;
    memset(&spec, 0, sizeof(spec));
    spec.name = n0; spec.msgproc = MfdMsgProc<0>; mfdId[0] = oapiRegisterMFDMode(spec);
    spec.name = n1; spec.msgproc = MfdMsgProc<1>; mfdId[1] = oapiRegisterMFDMode(spec);
    spec.name = n2; spec.msgproc = MfdMsgProc<2>; mfdId[2] = oapiRegisterMFDMode(spec);
}

DLLCLBK void ExitModule(HINSTANCE) {
    for (int i = 0; i < 3; i++)
        if (mfdId[i] >= 0) oapiUnregisterMFDMode(mfdId[i]);
}

DLLCLBK VESSEL* ovcInit(OBJHANDLE hvessel, int flightmodel) {
    return new Libelula(hvessel, flightmodel);
}

DLLCLBK void ovcExit(VESSEL* vessel) {
    delete static_cast<Libelula*>(vessel);
}
