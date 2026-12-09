#include "UpdateVerifier.h"

#include <QCryptographicHash>
#include <QStringList>
#include <openssl/evp.h>

namespace update {

QByteArray manifestMessage(const QString &version, const QString &sha256Hex) {
    return QStringLiteral("swarmnet-gcs|%1|%2").arg(version, sha256Hex.toLower()).toUtf8();
}

bool verifyEd25519(const QByteArray &publicKey32, const QByteArray &signature, const QByteArray &message) {
    if (publicKey32.size() != 32 || signature.size() != 64) return false;
    EVP_PKEY *key = EVP_PKEY_new_raw_public_key(EVP_PKEY_ED25519, nullptr,
                                                reinterpret_cast<const unsigned char *>(publicKey32.constData()),
                                                size_t(publicKey32.size()));
    if (!key) return false;
    EVP_MD_CTX *ctx = EVP_MD_CTX_new();
    bool ok = ctx && EVP_DigestVerifyInit(ctx, nullptr, nullptr, nullptr, key) == 1 &&
              EVP_DigestVerify(ctx, reinterpret_cast<const unsigned char *>(signature.constData()),
                               size_t(signature.size()),
                               reinterpret_cast<const unsigned char *>(message.constData()),
                               size_t(message.size())) == 1;
    EVP_MD_CTX_free(ctx);
    EVP_PKEY_free(key);
    return ok;
}

int compareVersions(const QString &a, const QString &b) {
    const QStringList pa = a.split(QLatin1Char('.')), pb = b.split(QLatin1Char('.'));
    for (int i = 0; i < std::max(pa.size(), pb.size()); ++i) {
        const int x = i < pa.size() ? pa[i].toInt() : 0;
        const int y = i < pb.size() ? pb[i].toInt() : 0;
        if (x != y) return x < y ? -1 : 1;
    }
    return 0;
}

UpdateCheck checkManifest(const QJsonObject &m, const QByteArray &publicKey32, const QString &current) {
    UpdateCheck c;
    c.version = m.value(QStringLiteral("version")).toString();
    c.file = m.value(QStringLiteral("file")).toString();
    const QString sha = m.value(QStringLiteral("sha256")).toString();
    const QByteArray sig = QByteArray::fromBase64(m.value(QStringLiteral("signature")).toString().toLatin1());
    if (c.version.isEmpty() || c.file.isEmpty() || sha.size() != 64) {
        c.reason = QStringLiteral("manifest incomplete");
    } else if (c.file.contains(QLatin1Char('/')) || c.file.startsWith(QLatin1Char('.'))) {
        c.reason = QStringLiteral("manifest names a file outside the update folder");
    } else if (!verifyEd25519(publicKey32, sig, manifestMessage(c.version, sha))) {
        c.reason = QStringLiteral("bad signature: not signed by the release key");
    } else if (compareVersions(c.version, current) <= 0) {
        c.reason = QStringLiteral("not newer than %1: downgrade refused").arg(current);
    } else {
        c.ok = true;
    }
    return c;
}

bool verifyBinary(const QByteArray &binary, const QJsonObject &m) {
    const QString want = m.value(QStringLiteral("sha256")).toString().toLower();
    return QString::fromLatin1(QCryptographicHash::hash(binary, QCryptographicHash::Sha256).toHex()) == want;
}

}  // namespace update
