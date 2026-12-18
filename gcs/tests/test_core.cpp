// Unit tests for the app's security-relevant core: TOTP codes, the self-update verifier, and how
// the local-model agent's tool calls turn into terminal commands.
// Signed fixtures come from gcs/tests/fixtures.json (written and kept in sync by tests/test_gcs.py
// with the same signing code the release tools use), so C++ and Python check each other.

#include "Agent.h"
#include "FlightPose.h"
#include "Totp.h"
#include "UpdateVerifier.h"

#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QtTest>

class CoreTest : public QObject {
    Q_OBJECT
private slots:
    void totpMatchesRfc6238() {
        // RFC 6238 SHA-1 seed "12345678901234567890" in base32:
        const QString b32 = QStringLiteral("GEZDGNBVGY3TQOJQGEZDGNBVGY3TQOJQ");
        QCOMPARE(totp::code(b32, 59), QStringLiteral("287082"));
        QCOMPARE(totp::code(b32, 1111111109), QStringLiteral("081804"));
        QCOMPARE(totp::code(b32, 1234567890), QStringLiteral("005924"));
    }

    void versionsCompareNumerically() {
        QVERIFY(update::compareVersions(QStringLiteral("0.10.0"), QStringLiteral("0.9.9")) > 0);
        QCOMPARE(update::compareVersions(QStringLiteral("1.2"), QStringLiteral("1.2.0")), 0);
        QVERIFY(update::compareVersions(QStringLiteral("1.0.0"), QStringLiteral("1.0.1")) < 0);
    }

    void manifestChecks() {
        const QString path = QStringLiteral(GCS_FIXTURES);
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly)) QSKIP("no fixtures: run pytest tests/test_gcs.py");
        const QJsonObject fx = QJsonDocument::fromJson(f.readAll()).object();
        const QByteArray pub = QByteArray::fromHex(fx.value(QStringLiteral("public_hex")).toString().toLatin1());
        const QJsonObject good = fx.value(QStringLiteral("good")).toObject();
        const QByteArray binary = fx.value(QStringLiteral("binary")).toString().toUtf8();

        const UpdateCheck ok = update::checkManifest(good, pub, QStringLiteral("0.1.0"));
        QVERIFY2(ok.ok, qPrintable(ok.reason));
        QVERIFY(update::verifyBinary(binary, good));
        QVERIFY(!update::verifyBinary(binary + "x", good));

        QVERIFY(!update::checkManifest(good, pub, QStringLiteral("9.0.0")).ok);  // downgrade refused
        QJsonObject tampered = good;
        tampered.insert(QStringLiteral("version"), QStringLiteral("9.9.9"));  // signature no longer matches
        QVERIFY(update::checkManifest(tampered, pub, QStringLiteral("0.1.0")).reason.contains(QStringLiteral("signature")));
        const QJsonObject wrongKey = fx.value(QStringLiteral("wrong_key")).toObject();
        QVERIFY(!update::checkManifest(wrongKey, pub, QStringLiteral("0.1.0")).ok);
        QJsonObject escape = good;
        escape.insert(QStringLiteral("file"), QStringLiteral("../evil"));
        QVERIFY(!update::checkManifest(escape, pub, QStringLiteral("0.1.0")).ok);
    }

    void agentParsesToolCallsFromAnyServer() {
        // OpenAI style: arguments as a JSON string; some local servers send an object instead
        const QJsonObject call1{{"id", "a"}, {"type", "function"},
                                {"function", QJsonObject{{"name", "command_drones"}, {"arguments", "{\"action\":\"hold\",\"drones\":[21]}"}}}};
        const QJsonObject call2{{"id", "b"}, {"type", "function"}, {"function", QJsonObject{{"name", "get_status"}, {"arguments", QJsonObject{}}}}};
        const QJsonObject msg{{"role", "assistant"}, {"content", ""}, {"tool_calls", QJsonArray{call1, call2}}};
        const QJsonObject resp{{"choices", QJsonArray{QJsonObject{{"message", msg}}}}};
        QString text, err;
        QList<Agent::ToolCall> calls;
        QVERIFY(Agent::parseResponse(resp, &text, &calls, &err));
        QCOMPARE(calls.size(), 2);
        QCOMPARE(Agent::toCommand(calls[0].name, calls[0].args), QStringLiteral("hold D21"));
        QCOMPARE(Agent::toCommand(calls[1].name, calls[1].args), QStringLiteral("status"));
        QJsonObject e{{"error", QJsonObject{{"message", "model not found"}}}};
        QVERIFY(!Agent::parseResponse(e, &text, &calls, &err));
        QCOMPARE(err, QStringLiteral("model not found"));
    }

    void agentToolsBecomeExactCommands() {
        const QJsonObject go{{"action", "goto"}, {"drones", QJsonArray{11, 12}}, {"east", 900}, {"north", 850.5}, {"altitude", 80}};
        QCOMPARE(Agent::toCommand(QStringLiteral("command_drones"), go), QStringLiteral("goto D11,D12 900 850.5 alt 80"));
        const QJsonObject orbit{{"action", "orbit"}, {"drones", QJsonArray{31}}, {"east", 1}, {"north", 2}, {"radius", 200}, {"duration", 60}};
        QCOMPARE(Agent::toCommand(QStringLiteral("command_drones"), orbit), QStringLiteral("orbit D31 1 2 r 200 for 60"));
        QVERIFY(Agent::toCommand(QStringLiteral("command_drones"), QJsonObject{{"action", "goto"}, {"drones", QJsonArray{1}}}).isEmpty());  // no point
        QCOMPARE(Agent::toCommand(QStringLiteral("decide_task"), QJsonObject{{"task", 3}, {"approve", false}}), QStringLiteral("reject 3"));
        QCOMPARE(Agent::toCommand(QStringLiteral("show"), QJsonObject{{"area", "ops"}, {"layer", "satellite"}}), QStringLiteral("area ops; layer satellite"));
        QCOMPARE(Agent::toCommand(QStringLiteral("analyse_model"), QJsonObject{{"codename", "FWX"}, {"revision", 1}}), QStringLiteral("analyse FWX rev 1"));
        QCOMPARE(Agent::toCommand(QStringLiteral("balance_model"), QJsonObject{{"target", "TWX"}, {"target_margin_pct", 12}}),
                 QStringLiteral("balance TWX target 12"));
        QVERIFY(Agent::toCommand(QStringLiteral("balance_model"), QJsonObject{{"target", "TWX; lost D11"}}).isEmpty());  // reject injection
        QCOMPARE(Agent::toCommand(QStringLiteral("open_cad"), QJsonObject{{"codename", "flx"}}), QStringLiteral("cad FLX"));
        QVERIFY(Agent::toCommand(QStringLiteral("open_cad"), QJsonObject{{"codename", "bad;code"}}).isEmpty());
        const QJsonObject synth{{"family", "flying_wing"}, {"payload_kg", 0.5}, {"endurance_min", 60}, {"max_span_m", 1.8}, {"write_code", "fws"}};
        QCOMPARE(Agent::toCommand(QStringLiteral("synthesize_aircraft"), synth),
                 QStringLiteral("synth family flying_wing payload 0.5 endurance 60 span 1.8 write FWS"));
        QVERIFY(Agent::toCommand(QStringLiteral("synthesize_aircraft"), QJsonObject{{"family", "flying_wing"}, {"payload_kg", 0.5}}).isEmpty());  // no endurance/range
        const QJsonObject bld{{"config", "v_tail"}, {"codename", "vtl"}, {"span_m", 2.2}, {"payload_kg", 0.6}, {"material", "composite"}};
        QCOMPARE(Agent::toCommand(QStringLiteral("build_aircraft"), bld),
                 QStringLiteral("build config v_tail code VTL span 2.2 payload 0.6 material composite"));
        QVERIFY(Agent::toCommand(QStringLiteral("build_aircraft"), QJsonObject{{"config", "ufo"}, {"codename", "VTL"}, {"span_m", 2.0}}).isEmpty());
        QCOMPARE(Agent::toCommand(QStringLiteral("flight_test"), QJsonObject{{"target", "TWX"}, {"alt_m", 500}}),
                 QStringLiteral("flighttest TWX alt 500"));
        QVERIFY(Agent::toCommand(QStringLiteral("flight_test"), QJsonObject{{"target", "TWX; lost D11"}}).isEmpty());
        const QJsonObject elec{{"target", "QPX"}, {"autopilot", "ardupilot"}, {"redundancy", "dual"}, {"export", true}};
        QCOMPARE(Agent::toCommand(QStringLiteral("generate_electronics"), elec),
                 QStringLiteral("electronics QPX autopilot ardupilot redundancy dual export"));
        QVERIFY(Agent::toCommand(QStringLiteral("generate_electronics"), QJsonObject{{"target", "QPX; lost D11"}}).isEmpty());
        const QJsonObject fly{{"codename", "fwx"}, {"maneuver", "stall"}, {"turbulence", "light"}, {"speed_mps", 14}};
        QCOMPARE(Agent::toCommand(QStringLiteral("fly_aircraft"), fly), QStringLiteral("fly FWX maneuver stall turbulence light speed 14"));
        QCOMPARE(Agent::toCommand(QStringLiteral("fly_aircraft"), QJsonObject{{"codename", "twx"}, {"maneuver", "spin"}}),
                 QStringLiteral("fly TWX maneuver spin"));
        QCOMPARE(Agent::toCommand(QStringLiteral("fly_aircraft"), QJsonObject{{"codename", "stx"}, {"maneuver", "developed-spin"}}),
                 QStringLiteral("fly STX maneuver developed-spin"));
        QCOMPARE(Agent::toCommand(QStringLiteral("fly_aircraft"), QJsonObject{{"codename", "flx"}, {"maneuver", "landing"}}),
                 QStringLiteral("fly FLX maneuver landing"));
        QCOMPARE(Agent::toCommand(QStringLiteral("fly_aircraft"), QJsonObject{{"codename", "FLX"}, {"maneuver", "loop; lost D11"}}),
                 QStringLiteral("fly FLX"));  // an unknown manoeuvre is dropped, not passed on
        QVERIFY(Agent::toCommand(QStringLiteral("fly_aircraft"), QJsonObject{{"codename", "FWX; lost D11"}}).isEmpty());
        QVERIFY(Agent::toCommand(QStringLiteral("format_disk"), {}).isEmpty());  // unknown tools do nothing
        QCOMPARE(Agent::tools().size(), 17);
    }

    void flightPoseInTheModelFrame() {
        // model frame: x aft, y right, z up; the nose points along -x
        auto near = [](const QVector3D &a, const QVector3D &b) { return (a - b).length() < 1e-5f; };
        const float c = std::cos(qDegreesToRadians(30.f)), s = std::sin(qDegreesToRadians(30.f));
        using flightpose::bodyToEarth, flightpose::modelFrame;
        // 30 degrees nose up: the nose rises
        QVERIFY(near(modelFrame(bodyToEarth(0, 30, 0)).rotatedVector({-1, 0, 0}), {-c, 0, s}));
        // banked 30 degrees right: the right wing goes down
        QVERIFY(near(modelFrame(bodyToEarth(0, 0, 30)).rotatedVector({0, 1, 0}), {0, c, -s}));
        // heading 90 degrees right (east): the nose turns to the right
        QVERIFY(near(modelFrame(bodyToEarth(90, 0, 0)).rotatedVector({-1, 0, 0}), {0, 1, 0}));
        // heading first, then pitch: nose up while pointing east
        QVERIFY(near(modelFrame(bodyToEarth(90, 30, 0)).rotatedVector({-1, 0, 0}), {0, c, s}));
    }

    void flightChannelsMoveEachSurfaceByItsRole() {
        using flightpose::surfaceDeflection;
        const QHash<QString, double> ch{{QStringLiteral("elevator"), 5}, {QStringLiteral("aileron"), 10}, {QStringLiteral("rudder"), 8}};
        // positive elevator: trailing edge down (nose down)
        QCOMPARE(surfaceDeflection(QStringLiteral("elevator"), 1, ch), 5.0);
        // positive aileron rolls right: the right one up, the left one down
        QCOMPARE(surfaceDeflection(QStringLiteral("aileron"), 1, ch), -10.0);
        QCOMPARE(surfaceDeflection(QStringLiteral("aileron"), -1, ch), 10.0);
        // elevons mix both
        QCOMPARE(surfaceDeflection(QStringLiteral("elevon"), 1, ch), -5.0);
        QCOMPARE(surfaceDeflection(QStringLiteral("elevon"), -1, ch), 15.0);
        // positive rudder yaws the nose left: trailing edge left
        QCOMPARE(surfaceDeflection(QStringLiteral("rudder"), 1, ch), -8.0);
        QCOMPARE(surfaceDeflection(QStringLiteral("flap"), 1, ch), 0.0);
    }
};

QTEST_MAIN(CoreTest)
#include "test_core.moc"
