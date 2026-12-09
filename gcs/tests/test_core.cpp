// Unit tests for the app's security-relevant core: TOTP codes, the self-update verifier, and how
// the local-model agent's tool calls turn into terminal commands.
// Signed fixtures come from gcs/tests/fixtures.json (written and kept in sync by tests/test_gcs.py
// with the same signing code the release tools use), so C++ and Python check each other.

#include "Agent.h"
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
        QVERIFY(Agent::toCommand(QStringLiteral("format_disk"), {}).isEmpty());  // unknown tools do nothing
        QCOMPARE(Agent::tools().size(), 10);
    }
};

QTEST_MAIN(CoreTest)
#include "test_core.moc"
