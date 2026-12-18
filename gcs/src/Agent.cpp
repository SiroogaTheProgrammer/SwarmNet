#include "Agent.h"

#include <QJsonDocument>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QRegularExpression>

namespace {
constexpr int kMaxRounds = 8;  // tool round-trips per operator message

const char *kSystem =
    "You are the assistant inside SwarmNet Ground Control, a desktop app that commands a swarm of drones "
    "(simulated or real) and designs, balances and inspects winged aircraft in 3D CAD. You act only through "
    "the tools. Drones are named D<id> in the app; pass plain numbers to tools. Positions are metres east and "
    "north of the area origin. Before acting on drones, call get_status. To design or optimize an aircraft, "
    "call synthesize_aircraft (SQP math optimizer) or build_aircraft (composes 10 complex multi-surface "
    "architectures — V-tail, T-tail, twin-boom, canard, tandem, biplane, flying wing, delta, quadplane — "
    "and auto-balances them via VLM — never invent aerodynamic numbers). Use balance_model to test CG/margin, "
    "flight_test for V-n gust/climb/turn/6-DoF qualification, fly_aircraft to fly a model in the nonlinear 6-DOF "
    "simulator (the test card, or one manoeuvre), and open_cad to show a model in 3D. "
    "Commands that act wait for the operator's approval, so say briefly what you are about to do and why. "
    "Never invent drone ids, task numbers or models: read them with the tools. Keep answers short and plain.";

QJsonObject fn(const char *name, const char *desc, const QJsonObject &props = {}, const QJsonArray &required = {}) {
    return QJsonObject{{"type", "function"},
                       {"function", QJsonObject{{"name", QLatin1String(name)}, {"description", QLatin1String(desc)},
                                                {"parameters", QJsonObject{{"type", "object"}, {"properties", props}, {"required", required}}}}}};
}
QJsonObject prop(const char *type, const char *desc) { return QJsonObject{{"type", QLatin1String(type)}, {"description", QLatin1String(desc)}}; }
QJsonObject enumProp(const QStringList &values, const char *desc) {
    return QJsonObject{{"type", "string"}, {"enum", QJsonArray::fromStringList(values)}, {"description", QLatin1String(desc)}};
}
QString num(const QJsonValue &v) { return QString::number(v.toDouble(), 'g', 8); }
}  // namespace

Agent::Agent(QObject *parent) : QObject(parent) { reset(); }

void Agent::reset() {
    cancel();
    messages_ = QJsonArray{QJsonObject{{"role", "system"}, {"content", QLatin1String(kSystem)}}};
}

void Agent::setBusy(bool b) {
    if (b == busy_) return;
    busy_ = b;
    emit busyChanged(b);
}

void Agent::cancel() {
    if (reply_) {
        reply_->disconnect(this);
        reply_->abort();
        reply_->deleteLater();
        reply_ = nullptr;
    }
    pending_.clear();
    order_.clear();
    setBusy(false);
}

QJsonArray Agent::tools() {
    const QJsonArray drones{QStringLiteral("drones")};
    return {
        fn("get_status", "The live swarm: every drone's id, model, navigation state, battery, mode and position; waiting task requests."),
        fn("command_drones", "Order one or more drones. goto: fly to (east, north) and stay; orbit: circle a point; hold: stay where it is; "
                             "rtb: return to base; resume: back to the survey; set_flight: keep a cruise speed and/or altitude.",
           QJsonObject{{"action", enumProp({"goto", "orbit", "hold", "rtb", "resume", "set_flight"}, "what to do")},
                       {"drones", QJsonObject{{"type", "array"}, {"items", QJsonObject{{"type", "integer"}}}, {"description", "drone ids, e.g. [11, 12]"}}},
                       {"east", prop("number", "metres east (goto, orbit)")},
                       {"north", prop("number", "metres north (goto, orbit)")},
                       {"altitude", prop("number", "metres, 20-150 (optional)")},
                       {"radius", prop("number", "orbit radius, metres (optional)")},
                       {"duration", prop("number", "orbit time, seconds (optional)")},
                       {"speed", prop("number", "cruise speed m/s, 2-20 (set_flight)")}},
           QJsonArray{QStringLiteral("action"), QStringLiteral("drones")}),
        fn("decide_task", "Approve or reject a waiting task request by its number.",
           QJsonObject{{"task", prop("integer", "task number")}, {"approve", prop("boolean", "true to approve, false to reject")}},
           QJsonArray{QStringLiteral("task"), QStringLiteral("approve")}),
        fn("list_scenarios", "Simulation scenarios that can be flown."),
        fn("start_simulation", "Start a scenario as a live simulation (the operator then logs in).",
           QJsonObject{{"scenario", prop("string", "scenario name, e.g. swarm_winged")}, {"speed", prop("number", "time speed-up, default 5")}},
           QJsonArray{QStringLiteral("scenario")}),
        fn("list_models", "The operator's drone models (designs) and physical units."),
        fn("analyse_model", "Aerodynamics and performance of a drone model: stall, trim, endurance, range, stability.",
           QJsonObject{{"codename", prop("string", "model code name, e.g. FWX")}, {"revision", prop("integer", "revision (default latest)")}},
           QJsonArray{QStringLiteral("codename")}),
        fn("balance_model", "Test weight & balance (CG, neutral point, static margin, loading scenarios, and exact battery-shift/ballast fixes) of a fleet model or uploaded .toml file.",
           QJsonObject{{"target", prop("string", "model code name (e.g. TWX) or path to a .toml model file")},
                       {"revision", prop("integer", "revision number (optional, fleet models only)")},
                       {"target_margin_pct", prop("number", "target static margin in percent, default 10")}},
           QJsonArray{QStringLiteral("target")}),
        fn("synthesize_aircraft", "Mathematically synthesize and certify an optimal winged aircraft for a mission using VLM aerodynamics, structural/propulsion mass buildup, SQP optimality certification, and 6-DoF dynamics. Optionally saves to fleet and opens in 3D CAD.",
           QJsonObject{{"family", enumProp({"all", "conventional", "twin_boom", "canard", "flying_wing", "delta"}, "airframe configuration family")},
                       {"payload_kg", prop("number", "payload mass in kg, e.g. 0.5")},
                       {"endurance_min", prop("number", "required endurance in minutes (set endurance_min or range_km)")},
                       {"range_km", prop("number", "required range in km (optional)")},
                       {"stall_max_mps", prop("number", "maximum stall speed in m/s, default 11")},
                       {"max_span_m", prop("number", "maximum wingspan in metres, default 2.0")},
                       {"material", enumProp({"printed", "foam", "composite"}, "airframe construction material")},
                       {"objective", enumProp({"min_mass", "min_power", "max_endurance"}, "optimization objective")},
                       {"starts", prop("integer", "multistart solves per airfoil (1 = quick, 2 = thorough)")},
                       {"write_code", prop("string", "optional 2-8 char uppercase code name (e.g. FWS) to save as a fleet model and open in 3D CAD")}},
           QJsonArray{QStringLiteral("family"), QStringLiteral("payload_kg")}),
        fn("open_cad", "Open a drone model in the interactive 3D CAD studio.",
           QJsonObject{{"codename", prop("string", "model code name, e.g. TWX or FLX")}},
           QJsonArray{QStringLiteral("codename")}),
        fn("build_aircraft", "Compose a complex multi-surface aircraft (conventional, v_tail, t_tail, twin_boom, canard, tandem_wing, biplane, flying_wing, delta, quadplane), auto-balance its CG via VLM to target static margin, validate with 6-DoF dynamics, save to fleet, and open in 3D CAD.",
           QJsonObject{{"config", enumProp({"conventional", "v_tail", "t_tail", "twin_boom", "canard", "tandem_wing", "biplane", "flying_wing", "delta", "quadplane"}, "aircraft architecture")},
                       {"codename", prop("string", "2-8 char uppercase fleet code name, e.g. VTL or BPL")},
                       {"span_m", prop("number", "wingspan in metres (0.5-8.0)")},
                       {"payload_kg", prop("number", "mission payload mass in kg, default 0.4")},
                       {"battery_wh", prop("number", "battery energy in Wh, default 90")},
                       {"airfoil", prop("string", "airfoil name (optional, e.g. sd7037, naca4412, mh60)")},
                       {"material", enumProp({"printed", "foam", "composite"}, "construction material")},
                       {"target_margin_pct", prop("number", "target static margin in percent, default 10")}},
           QJsonArray{QStringLiteral("config"), QStringLiteral("codename"), QStringLiteral("span_m")}),
        fn("flight_test", "Run a full V-n maneuver & Pratt gust envelope, climb/turn performance, and CG-sweep 6-DoF qualification check on any fleet model or .toml file.",
           QJsonObject{{"target", prop("string", "model code name (e.g. TWX) or path to a .toml file")},
                       {"revision", prop("integer", "revision number (optional)")},
                       {"alt_m", prop("number", "test altitude in metres, default 0")}},
           QJsonArray{QStringLiteral("target")}),
        fn("fly_aircraft", "Fly a winged fleet model in the nonlinear six-degree-of-freedom simulator. Without a manoeuvre it runs the "
                           "whole flight-test card: trim, level-flight envelope, dynamic modes, MIL-F-8785C handling qualities, the "
                           "standard manoeuvres, discrete gusts against Pratt, and a minute of turbulence with attitude hold.",
           QJsonObject{{"codename", prop("string", "model code name, e.g. FWX")},
                       {"maneuver", enumProp({"elevator-doublet", "aileron-doublet", "rudder-doublet", "phugoid", "stall", "spin", "developed-spin", "landing", "none"},
                                             "one manoeuvre to fly (optional; omit for the full card)")},
                       {"turbulence", enumProp({"none", "light", "moderate", "severe"}, "Dryden turbulence (optional)")},
                       {"speed_mps", prop("number", "airspeed, m/s (optional; default the trim speed)")},
                       {"revision", prop("integer", "revision number (optional)")}},
           QJsonArray{QStringLiteral("codename")}),
        fn("generate_electronics", "Generate a complete UAV electronics, power-tree, FC pinout, 3D wire-harness (AWG & voltage drop), ERC check, SVG schematic, KiCad netlist, CSV BOM, and ArduPilot .param package for a fleet model or .toml file.",
           QJsonObject{{"target", prop("string", "model code name (e.g. QPX, FWX, STX) or path to a .toml file")},
                       {"revision", prop("integer", "revision number (optional)")},
                       {"autopilot", enumProp({"ardupilot", "px4"}, "target autopilot stack (optional)")},
                       {"redundancy", enumProp({"auto", "minimal", "standard", "dual"}, "redundancy tier (optional)")},
                       {"export", prop("boolean", "write SVG schematic, KiCad .net, CSV BOM, JSON & .param to out/electronics/<CODE>")}},
           QJsonArray{QStringLiteral("target")}),
        fn("run_tests", "Run a test suite and report the result.",
           QJsonObject{{"suite", enumProp({"pytest", "scenarios", "fleet", "lint"}, "which suite")}}, QJsonArray{QStringLiteral("suite")}),
        fn("show", "Switch what the operator sees: an area of the app and optionally the map imagery.",
           QJsonObject{{"area", enumProp({"home", "ops", "sim", "test", "code", "field", "design", "electronics"}, "area: sim and field open Operations → Launch, test opens Code → Tests")},
                       {"layer", enumProp({"none", "sim", "satellite"}, "map imagery (optional)")}},
           QJsonArray{QStringLiteral("area")}),
        fn("terminal", "Run any other terminal command (see the terminal's `help`), e.g. `units`, `log FWX-01`, `tasks`.",
           QJsonObject{{"command", prop("string", "the command line")}}, QJsonArray{QStringLiteral("command")}),
    };
}

QString Agent::toCommand(const QString &name, const QJsonObject &a) {
    if (name == QStringLiteral("get_status")) return QStringLiteral("status");
    if (name == QStringLiteral("list_scenarios")) return QStringLiteral("sim list");
    if (name == QStringLiteral("list_models")) return QStringLiteral("models");
    if (name == QStringLiteral("terminal")) return a.value(QStringLiteral("command")).toString().trimmed();
    if (name == QStringLiteral("decide_task"))
        return QStringLiteral("%1 %2").arg(a.value(QStringLiteral("approve")).toBool() ? QStringLiteral("approve") : QStringLiteral("reject"))
            .arg(a.value(QStringLiteral("task")).toInt());
    if (name == QStringLiteral("start_simulation")) {
        QString c = QStringLiteral("sim start ") + a.value(QStringLiteral("scenario")).toString();
        if (a.contains(QStringLiteral("speed"))) c += QStringLiteral(" speed ") + num(a.value(QStringLiteral("speed")));
        return c;
    }
    if (name == QStringLiteral("analyse_model")) {
        QString c = QStringLiteral("analyse ") + a.value(QStringLiteral("codename")).toString();
        if (a.value(QStringLiteral("revision")).toInt() > 0) c += QStringLiteral(" rev %1").arg(a.value(QStringLiteral("revision")).toInt());
        return c;
    }
    if (name == QStringLiteral("balance_model")) {
        const QString target = a.value(QStringLiteral("target")).toString().trimmed();
        if (target.isEmpty() || target.contains(QLatin1Char(';')) || target.contains(QLatin1Char(' '))) return {};
        QString c = QStringLiteral("balance ") + target;
        if (a.value(QStringLiteral("revision")).toInt() > 0) c += QStringLiteral(" rev %1").arg(a.value(QStringLiteral("revision")).toInt());
        if (a.contains(QStringLiteral("target_margin_pct"))) c += QStringLiteral(" target ") + num(a.value(QStringLiteral("target_margin_pct")));
        return c;
    }
    if (name == QStringLiteral("open_cad")) {
        const QString code = a.value(QStringLiteral("codename")).toString().trimmed().toUpper();
        if (!QRegularExpression(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$")).match(code).hasMatch()) return {};
        return QStringLiteral("cad ") + code;
    }
    if (name == QStringLiteral("flight_test")) {
        const QString target = a.value(QStringLiteral("target")).toString().trimmed();
        if (target.isEmpty() || target.contains(QLatin1Char(';')) || target.contains(QLatin1Char(' '))) return {};
        QString c = QStringLiteral("flighttest ") + target;
        if (a.value(QStringLiteral("revision")).toInt() > 0) c += QStringLiteral(" rev %1").arg(a.value(QStringLiteral("revision")).toInt());
        if (a.contains(QStringLiteral("alt_m"))) c += QStringLiteral(" alt ") + num(a.value(QStringLiteral("alt_m")));
        return c;
    }
    if (name == QStringLiteral("fly_aircraft")) {
        const QString code = a.value(QStringLiteral("codename")).toString().trimmed().toUpper();
        if (!QRegularExpression(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$")).match(code).hasMatch()) return {};
        QString c = QStringLiteral("fly ") + code;
        static const QStringList kManeuvers{QStringLiteral("elevator-doublet"), QStringLiteral("aileron-doublet"), QStringLiteral("rudder-doublet"),
                                            QStringLiteral("phugoid"), QStringLiteral("stall"), QStringLiteral("spin"),
                                            QStringLiteral("developed-spin"), QStringLiteral("landing"), QStringLiteral("none")};
        static const QStringList kTurb{QStringLiteral("none"), QStringLiteral("light"), QStringLiteral("moderate"), QStringLiteral("severe")};
        const QString m = a.value(QStringLiteral("maneuver")).toString().trimmed().toLower();
        if (kManeuvers.contains(m)) c += QStringLiteral(" maneuver ") + m;
        const QString tb = a.value(QStringLiteral("turbulence")).toString().trimmed().toLower();
        if (kTurb.contains(tb)) c += QStringLiteral(" turbulence ") + tb;
        if (a.value(QStringLiteral("speed_mps")).toDouble() > 0) c += QStringLiteral(" speed ") + num(a.value(QStringLiteral("speed_mps")));
        if (a.value(QStringLiteral("revision")).toInt() > 0) c += QStringLiteral(" rev %1").arg(a.value(QStringLiteral("revision")).toInt());
        return c;
    }
    if (name == QStringLiteral("generate_electronics")) {
        static const QStringList kAutopilots{QStringLiteral("ardupilot"), QStringLiteral("px4")};
        static const QStringList kRedundancies{QStringLiteral("auto"), QStringLiteral("minimal"), QStringLiteral("standard"),
                                               QStringLiteral("dual")};
        const QString target = a.value(QStringLiteral("target")).toString().trimmed();
        if (target.isEmpty() || target.contains(QLatin1Char(';')) || target.contains(QLatin1Char(' '))
            || target.contains(QLatin1Char('\n')))
            return {};
        QString c = QStringLiteral("electronics ") + target;
        if (a.value(QStringLiteral("revision")).toInt() > 0) c += QStringLiteral(" rev %1").arg(a.value(QStringLiteral("revision")).toInt());
        const QString ap = a.value(QStringLiteral("autopilot")).toString().trimmed().toLower();
        if (kAutopilots.contains(ap)) c += QStringLiteral(" autopilot ") + ap;
        const QString red = a.value(QStringLiteral("redundancy")).toString().trimmed().toLower();
        if (kRedundancies.contains(red)) c += QStringLiteral(" redundancy ") + red;
        if (a.value(QStringLiteral("export")).toBool()) c += QStringLiteral(" export");
        return c;
    }
    if (name == QStringLiteral("build_aircraft")) {
        static const QStringList kConfigs{QStringLiteral("conventional"), QStringLiteral("v_tail"), QStringLiteral("t_tail"),
                                          QStringLiteral("twin_boom"), QStringLiteral("canard"), QStringLiteral("tandem_wing"),
                                          QStringLiteral("biplane"), QStringLiteral("flying_wing"), QStringLiteral("delta"),
                                          QStringLiteral("quadplane")};
        static const QStringList kMaterials{QStringLiteral("printed"), QStringLiteral("foam"), QStringLiteral("composite")};
        const QString cfg = a.value(QStringLiteral("config")).toString().trimmed().toLower();
        const QString code = a.value(QStringLiteral("codename")).toString().trimmed().toUpper();
        const double span = a.value(QStringLiteral("span_m")).toDouble();
        if (!kConfigs.contains(cfg) || !QRegularExpression(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$")).match(code).hasMatch()
            || span < 0.5 || span > 8.0)
            return {};
        QString c = QStringLiteral("build config %1 code %2 span %3").arg(cfg, code, num(span));
        if (a.contains(QStringLiteral("payload_kg"))) c += QStringLiteral(" payload ") + num(a.value(QStringLiteral("payload_kg")));
        if (a.contains(QStringLiteral("battery_wh"))) c += QStringLiteral(" battery ") + num(a.value(QStringLiteral("battery_wh")));
        const QString foil = a.value(QStringLiteral("airfoil")).toString().trimmed().toLower();
        if (!foil.isEmpty()) {
            if (!QRegularExpression(QStringLiteral("^[a-z0-9_]+$")).match(foil).hasMatch()) return {};
            c += QStringLiteral(" airfoil ") + foil;
        }
        const QString mat = a.value(QStringLiteral("material")).toString().trimmed().toLower();
        if (kMaterials.contains(mat)) c += QStringLiteral(" material ") + mat;
        if (a.contains(QStringLiteral("target_margin_pct"))) c += QStringLiteral(" margin ") + num(a.value(QStringLiteral("target_margin_pct")));
        return c;
    }
    if (name == QStringLiteral("synthesize_aircraft")) {
        static const QStringList kFamilies{QStringLiteral("all"), QStringLiteral("conventional"), QStringLiteral("twin_boom"),
                                           QStringLiteral("canard"), QStringLiteral("flying_wing"), QStringLiteral("delta")};
        static const QStringList kMaterials{QStringLiteral("printed"), QStringLiteral("foam"), QStringLiteral("composite")};
        static const QStringList kObjectives{QStringLiteral("min_mass"), QStringLiteral("min_power"), QStringLiteral("max_endurance")};
        const QString fam = a.value(QStringLiteral("family")).toString().trimmed().toLower();
        const double payload = a.value(QStringLiteral("payload_kg")).toDouble();
        const double endur = a.value(QStringLiteral("endurance_min")).toDouble();
        const double range = a.value(QStringLiteral("range_km")).toDouble();
        if (!kFamilies.contains(fam) || payload <= 0.0 || (endur <= 0.0 && range <= 0.0)) return {};
        QString c = QStringLiteral("synth family %1 payload %2").arg(fam, num(payload));
        if (endur > 0.0) c += QStringLiteral(" endurance ") + num(endur);
        if (range > 0.0) c += QStringLiteral(" range ") + num(range);
        if (a.value(QStringLiteral("stall_max_mps")).toDouble() > 0.0) c += QStringLiteral(" stall ") + num(a.value(QStringLiteral("stall_max_mps")));
        if (a.value(QStringLiteral("max_span_m")).toDouble() > 0.0) c += QStringLiteral(" span ") + num(a.value(QStringLiteral("max_span_m")));
        const QString mat = a.value(QStringLiteral("material")).toString().trimmed().toLower();
        if (kMaterials.contains(mat)) c += QStringLiteral(" material ") + mat;
        const QString obj = a.value(QStringLiteral("objective")).toString().trimmed().toLower();
        if (kObjectives.contains(obj)) c += QStringLiteral(" objective ") + obj;
        const int starts = a.value(QStringLiteral("starts")).toInt();
        if (starts >= 1 && starts <= 5) c += QStringLiteral(" starts %1").arg(starts);
        const QString writeCode = a.value(QStringLiteral("write_code")).toString().trimmed().toUpper();
        if (!writeCode.isEmpty()) {
            if (!QRegularExpression(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$")).match(writeCode).hasMatch()) return {};
            c += QStringLiteral(" write ") + writeCode;
        }
        return c;
    }
    if (name == QStringLiteral("run_tests")) return QStringLiteral("test ") + a.value(QStringLiteral("suite")).toString();
    if (name == QStringLiteral("show")) {
        QString c = QStringLiteral("area ") + a.value(QStringLiteral("area")).toString();
        if (a.contains(QStringLiteral("layer"))) c += QStringLiteral("; layer ") + a.value(QStringLiteral("layer")).toString();
        return c;
    }
    if (name == QStringLiteral("command_drones")) {
        QString action = a.value(QStringLiteral("action")).toString();
        QStringList ids;
        for (const QJsonValue &v : a.value(QStringLiteral("drones")).toArray()) ids << QStringLiteral("D%1").arg(v.toInt());
        if (ids.isEmpty() || action.isEmpty()) return {};
        if (action == QStringLiteral("set_flight")) action = QStringLiteral("flight");
        QString c = action + QLatin1Char(' ') + ids.join(QLatin1Char(','));
        if (action == QStringLiteral("goto") || action == QStringLiteral("orbit")) {
            if (!a.contains(QStringLiteral("east")) || !a.contains(QStringLiteral("north"))) return {};
            c += QStringLiteral(" %1 %2").arg(num(a.value(QStringLiteral("east"))), num(a.value(QStringLiteral("north"))));
        }
        if (a.contains(QStringLiteral("radius"))) c += QStringLiteral(" r ") + num(a.value(QStringLiteral("radius")));
        if (a.contains(QStringLiteral("duration"))) c += QStringLiteral(" for ") + num(a.value(QStringLiteral("duration")));
        if (a.contains(QStringLiteral("altitude"))) c += QStringLiteral(" alt ") + num(a.value(QStringLiteral("altitude")));
        if (a.contains(QStringLiteral("speed"))) c += QStringLiteral(" speed ") + num(a.value(QStringLiteral("speed")));
        return c;
    }
    return {};
}

bool Agent::parseResponse(const QJsonObject &resp, QString *text, QList<ToolCall> *calls, QString *error) {
    if (resp.contains(QStringLiteral("error"))) {
        const QJsonValue e = resp.value(QStringLiteral("error"));
        *error = e.isObject() ? e.toObject().value(QStringLiteral("message")).toString() : e.toString();
        return false;
    }
    const QJsonObject msg = resp.value(QStringLiteral("choices")).toArray().at(0).toObject().value(QStringLiteral("message")).toObject();
    if (msg.isEmpty()) {
        *error = QStringLiteral("the model returned no message");
        return false;
    }
    *text = msg.value(QStringLiteral("content")).toString();
    for (const QJsonValue &v : msg.value(QStringLiteral("tool_calls")).toArray()) {
        const QJsonObject tc = v.toObject();
        const QJsonObject f = tc.value(QStringLiteral("function")).toObject();
        ToolCall call{tc.value(QStringLiteral("id")).toString(), f.value(QStringLiteral("name")).toString(), {}};
        const QJsonValue raw = f.value(QStringLiteral("arguments"));  // a JSON string by the spec; some servers send an object
        call.args = raw.isObject() ? raw.toObject() : QJsonDocument::fromJson(raw.toString().toUtf8()).object();
        if (call.id.isEmpty()) call.id = QStringLiteral("call_%1").arg(calls->size());
        calls->append(call);
    }
    return true;
}

void Agent::ask(const QString &text) {
    if (busy_) return;
    messages_.append(QJsonObject{{"role", "user"}, {"content", text}});
    rounds_ = 0;
    send();
}

void Agent::send() {
    if (++rounds_ > kMaxRounds) {
        setBusy(false);
        emit failed(tr("stopped after %1 tool rounds").arg(kMaxRounds));
        return;
    }
    setBusy(true);
    QNetworkRequest req(url_.resolved(QUrl(QStringLiteral("/v1/chat/completions"))));
    req.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));
    req.setTransferTimeout(180000);  // local models on a CPU can take a while
    const QJsonObject body{{"model", model_}, {"messages", messages_}, {"tools", tools()}, {"tool_choice", "auto"},
                           {"stream", false}, {"temperature", 0.2}};
    reply_ = net_.post(req, QJsonDocument(body).toJson(QJsonDocument::Compact));
    connect(reply_, &QNetworkReply::finished, this, [this, r = reply_]() {
        r->deleteLater();
        if (r != reply_) return;
        reply_ = nullptr;
        const QByteArray data = r->readAll();
        if (r->error() != QNetworkReply::NoError && data.isEmpty()) {
            setBusy(false);
            emit failed(tr("no model at %1 (%2)").arg(url_.toString(), r->errorString()));
            return;
        }
        QString text, error;
        QList<ToolCall> calls;
        if (!parseResponse(QJsonDocument::fromJson(data).object(), &text, &calls, &error)) {
            setBusy(false);
            emit failed(error.isEmpty() ? QString::fromUtf8(data.left(300)) : error);
            return;
        }
        QJsonObject assistant{{"role", "assistant"}, {"content", text}};
        if (!calls.isEmpty()) {
            QJsonArray tc;
            for (const ToolCall &c : calls)
                tc.append(QJsonObject{{"id", c.id}, {"type", "function"},
                                      {"function", QJsonObject{{"name", c.name}, {"arguments", QString::fromUtf8(QJsonDocument(c.args).toJson(QJsonDocument::Compact))}}}});
            assistant.insert(QStringLiteral("tool_calls"), tc);
        }
        messages_.append(assistant);
        if (calls.isEmpty()) {
            setBusy(false);
            emit replied(text);
            return;
        }
        if (!text.trimmed().isEmpty()) emit replied(text);
        pending_.clear();
        order_.clear();
        for (const ToolCall &c : calls) {
            pending_.insert(c.id, QString());
            order_ << c.id;
        }
        for (const ToolCall &c : calls) emit toolRequested(c);
    });
}

void Agent::toolResult(const QString &id, const QString &text) {
    if (!pending_.contains(id)) return;
    pending_[id] = text.isEmpty() ? QStringLiteral("(no output)") : text;
    for (const QString &k : order_)
        if (pending_.value(k).isEmpty()) return;  // still waiting for another call
    for (const QString &k : order_) messages_.append(QJsonObject{{"role", "tool"}, {"tool_call_id", k}, {"content", pending_.value(k)}});
    pending_.clear();
    order_.clear();
    send();
}

void Agent::listModels(std::function<void(const QStringList &, const QString &)> done) {
    QNetworkRequest req(url_.resolved(QUrl(QStringLiteral("/v1/models"))));
    req.setTransferTimeout(5000);
    QNetworkReply *r = net_.get(req);
    connect(r, &QNetworkReply::finished, this, [r, done]() {
        r->deleteLater();
        if (r->error() != QNetworkReply::NoError) {
            done({}, r->errorString());
            return;
        }
        QStringList names;
        for (const QJsonValue &v : QJsonDocument::fromJson(r->readAll()).object().value(QStringLiteral("data")).toArray())
            names << v.toObject().value(QStringLiteral("id")).toString();
        done(names, QString());
    });
}

// ================================================================ model server
#include <QProcess>
#include <QProcessEnvironment>
#include <QStandardPaths>
#include <QTimer>

ModelServer::ModelServer(QObject *parent) : QObject(parent) {
    idle_ = new QTimer(this);
    idle_->setSingleShot(true);
    connect(idle_, &QTimer::timeout, this, [this]() {
        if (!ours()) return;
        emit message(tr("model server stopped after %1 min without use (it starts again when needed)").arg(idleMin_), false);
        stop();
    });
    poll_ = new QTimer(this);
    poll_->setInterval(500);
    connect(poll_, &QTimer::timeout, this, [this]() {
        if (--pollsLeft_ < 0) {
            poll_->stop();
            setState(State::Failed);
            finishWaiters(false, tr("the model server did not answer within 90 s"));
            return;
        }
        probe([this](bool up, const QStringList &models) {
            if (!up || state_ != State::Starting) return;
            poll_->stop();
            afterUp(models);
        });
    });
}

ModelServer::~ModelServer() {
    if (proc_ && proc_->state() != QProcess::NotRunning) {  // never leave a model eating memory
        proc_->terminate();
        if (!proc_->waitForFinished(3000)) proc_->kill();
    }
}

bool ModelServer::ours() const { return proc_ && proc_->state() != QProcess::NotRunning; }

bool ModelServer::ollama() const {
    return resolvedCommand().contains(QStringLiteral("ollama")) || url_.port() == 11434;
}

QString ModelServer::resolvedCommand() const {
    if (!command_.isEmpty()) return command_;
    const QString o = QStandardPaths::findExecutable(QStringLiteral("ollama"));
    return o.isEmpty() ? QString() : o + QStringLiteral(" serve");
}

void ModelServer::setIdleMinutes(int m) {
    idleMin_ = std::max(0, m);
    touch();
}

void ModelServer::touch() {
    if (ours() && idleMin_ > 0) idle_->start(idleMin_ * 60 * 1000);
}

QString ModelServer::stateText() const {
    switch (state_) {
    case State::Off: return tr("○ MODEL OFF");
    case State::Starting: return tr("◌ MODEL STARTING");
    case State::Pulling: return tr("◌ DOWNLOADING MODEL");
    case State::Up: return tr("● MODEL UP");
    case State::External: return tr("● MODEL UP (EXTERNAL)");
    case State::Failed: return tr("✕ MODEL FAILED");
    }
    return {};
}

void ModelServer::setState(State s) {
    if (s == state_) return;
    state_ = s;
    emit stateChanged();
}

void ModelServer::finishWaiters(bool ok, const QString &msg) {
    const auto waiters = std::exchange(waiters_, {});
    for (const auto &w : waiters) w(ok, msg);
}

void ModelServer::probe(std::function<void(bool, const QStringList &)> done) {
    QNetworkRequest req(url_.resolved(QUrl(QStringLiteral("/v1/models"))));
    req.setTransferTimeout(1500);
    QNetworkReply *r = net_.get(req);
    connect(r, &QNetworkReply::finished, this, [r, done]() {
        r->deleteLater();
        if (r->error() != QNetworkReply::NoError) return done(false, {});
        QStringList names;
        for (const QJsonValue &v : QJsonDocument::fromJson(r->readAll()).object().value(QStringLiteral("data")).toArray())
            names << v.toObject().value(QStringLiteral("id")).toString();
        done(true, names);
    });
}

void ModelServer::afterUp(const QStringList &models) {
    // Ollama names models "qwen2.5:7b-instruct"; a bare "qwen2.5" means ":latest"
    const bool have = !ollama() || models.contains(model_) || models.contains(model_ + QStringLiteral(":latest"));
    if (!have) {
        setState(ours() ? State::Up : State::External);
        emit needsPull(model_);
        finishWaiters(false, tr("model %1 is not downloaded yet").arg(model_));
        return;
    }
    setState(ours() ? State::Up : State::External);
    touch();
    finishWaiters(true, ours() ? tr("model server up (started by SwarmNet): %1").arg(model_)
                               : tr("using the model server already running at %1").arg(url_.toString()));
}

void ModelServer::ensure(std::function<void(bool, const QString &)> done) {
    if (state_ == State::Up || state_ == State::External) {
        touch();
        return done(true, QString());
    }
    waiters_ << done;
    if (state_ == State::Starting || state_ == State::Pulling) return;  // already on its way
    probe([this](bool up, const QStringList &models) {
        if (up) return afterUp(models);
        const QString cmd = resolvedCommand();
        if (cmd.isEmpty()) {
            setState(State::Failed);
            finishWaiters(false, tr("no local model server: install Ollama (curl -fsSL https://ollama.com/install.sh | sh), "
                                    "or tell the app how to start yours: agent server llama-server -m <model.gguf> --port 8080"));
            return;
        }
        QStringList parts = QProcess::splitCommand(cmd);
        const QString program = parts.takeFirst();
        delete proc_;
        proc_ = new QProcess(this);
        proc_->setProcessChannelMode(QProcess::MergedChannels);
        QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
        if (cmd.contains(QStringLiteral("ollama"))) env.insert(QStringLiteral("OLLAMA_HOST"), url_.authority());  // listen where the agent looks
        proc_->setProcessEnvironment(env);
        connect(proc_, &QProcess::readyRead, this, [this]() { lastOutput_ = (lastOutput_ + QString::fromUtf8(proc_->readAll())).right(600); });
        connect(proc_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) {
            idle_->stop();
            if (state_ == State::Starting) {
                poll_->stop();
                setState(State::Failed);
                finishWaiters(false, tr("the model server exited (%1): %2").arg(code).arg(lastOutput_.trimmed().section(QLatin1Char('\n'), -2)));
            } else {
                setState(State::Off);
            }
        });
        emit message(tr("starting the local model server: %1").arg(cmd), false);
        setState(State::Starting);
        lastOutput_.clear();
        proc_->start(program, parts);
        pollsLeft_ = 180;  // 90 s
        poll_->start();
    });
}

void ModelServer::pull(std::function<void(bool)> done) {
    const QString exe = QStandardPaths::findExecutable(QStringLiteral("ollama"));
    if (exe.isEmpty()) {
        emit message(tr("downloading models needs Ollama; with another server, download %1 yourself").arg(model_), true);
        return done(false);
    }
    setState(State::Pulling);
    auto *p = new QProcess(this);
    p->setProcessChannelMode(QProcess::MergedChannels);
    QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    env.insert(QStringLiteral("OLLAMA_HOST"), url_.authority());
    p->setProcessEnvironment(env);
    connect(p, &QProcess::readyRead, this, [this, p]() {
        // progress bars redraw with \r: every redraw is a line here
        for (const QString &l : QString::fromUtf8(p->readAll()).split(QRegularExpression(QStringLiteral("[\\r\\n]")), Qt::SkipEmptyParts))
            emit pullLine(l.trimmed().remove(QRegularExpression(QStringLiteral("\\x1b\\[[0-9;?]*[A-Za-z]"))));
    });
    connect(p, &QProcess::finished, this, [this, p, done](int code, QProcess::ExitStatus) {
        p->deleteLater();
        setState(ours() ? State::Up : State::External);
        done(code == 0);
    });
    p->start(exe, {QStringLiteral("pull"), model_});
}

void ModelServer::stop() {
    idle_->stop();
    poll_->stop();
    if (ours()) {
        proc_->terminate();
        if (!proc_->waitForFinished(4000)) proc_->kill();
        setState(State::Off);
        emit message(tr("model server stopped; its memory is free"), false);
        finishWaiters(false, tr("stopped"));
        return;
    }
    if (state_ == State::External && ollama()) {  // not ours to stop: unload the model instead
        QNetworkRequest req(url_.resolved(QUrl(QStringLiteral("/api/generate"))));
        req.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));
        QNetworkReply *r = net_.post(req, QJsonDocument(QJsonObject{{"model", model_}, {"keep_alive", 0}}).toJson(QJsonDocument::Compact));
        connect(r, &QNetworkReply::finished, this, [this, r]() {
            r->deleteLater();
            emit message(r->error() == QNetworkReply::NoError ? tr("model %1 unloaded from memory (the server was not started by SwarmNet, so it keeps running)").arg(model_)
                                                              : tr("could not unload the model: %1").arg(r->errorString()),
                         r->error() != QNetworkReply::NoError);
        });
        setState(State::Off);
        return;
    }
    setState(State::Off);
    emit message(tr("no model server was started by SwarmNet"), false);
}
