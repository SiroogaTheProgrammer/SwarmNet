#pragma once
// Drone software releases: package the current SwarmNet code, sign it with the release key and
// start a canary-first update campaign (commander only); watch every drone's progress.

#include <QJsonArray>
#include <QWidget>

class ApiClient;
class QLineEdit;
class QLabel;
class QPlainTextEdit;
class QTableWidget;
class QPushButton;

class ReleasePanel : public QWidget {
    Q_OBJECT
public:
    explicit ReleasePanel(ApiClient *api, QWidget *parent = nullptr);
    void setCampaigns(const QJsonArray &campaigns);

signals:
    void keyCreated();

private:
    void refreshKeyStatus();
    void generateKey();
    void buildSignPush();
    bool run(const QStringList &args, QString *out);
    void log(const QString &s);

    ApiClient *api_;
    QLabel *keyStatus_;
    QPushButton *keyBtn_, *pushBtn_;
    QLineEdit *version_;
    QTableWidget *table_;
    QPlainTextEdit *log_;
    int campaignCount_ = 0;
};
