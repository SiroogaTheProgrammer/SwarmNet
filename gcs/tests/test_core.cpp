// Unit tests for the app's security-relevant core: TOTP codes and the self-update verifier.
// Signed fixtures come from gcs/tests/fixtures.json (written and kept in sync by tests/test_gcs.py
// with the same signing code the release tools use), so C++ and Python check each other.

#include "Totp.h"
#include "UpdateVerifier.h"

#include <QFile>
#include <QJsonDocument>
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
};

QTEST_MAIN(CoreTest)
#include "test_core.moc"
