#include "Totp.h"

#include <QMessageAuthenticationCode>
#include <QtEndian>

namespace totp {

QByteArray base32Decode(const QString &secret) {
    static const QString alphabet = QStringLiteral("ABCDEFGHIJKLMNOPQRSTUVWXYZ234567");
    QByteArray out;
    quint32 buffer = 0;
    int bits = 0;
    for (QChar ch : secret.toUpper()) {
        if (ch == QLatin1Char('=') || ch.isSpace()) continue;
        const int v = alphabet.indexOf(ch);
        if (v < 0) return {};
        buffer = (buffer << 5) | quint32(v);
        bits += 5;
        if (bits >= 8) {
            bits -= 8;
            out.append(char((buffer >> bits) & 0xFF));
        }
    }
    return out;
}

QString code(const QString &secret, qint64 unixTime) {
    const QByteArray key = base32Decode(secret);
    if (key.isEmpty()) return {};
    const quint64 counter = quint64(unixTime / 30);
    QByteArray msg(8, 0);
    qToBigEndian(counter, msg.data());
    const QByteArray mac = QMessageAuthenticationCode::hash(msg, key, QCryptographicHash::Sha1);
    const int off = mac.at(mac.size() - 1) & 0x0F;
    const quint32 value = (quint32(uchar(mac[off]) & 0x7F) << 24) | (quint32(uchar(mac[off + 1])) << 16) |
                          (quint32(uchar(mac[off + 2])) << 8) | quint32(uchar(mac[off + 3]));
    return QStringLiteral("%1").arg(value % 1000000, 6, 10, QLatin1Char('0'));
}

}  // namespace totp
