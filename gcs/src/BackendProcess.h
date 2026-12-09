#pragma once
// Starts, stops and restarts the SwarmNet backend (python -m swarmnet.sim.swarm.live) as a child
// process, so the app can run a scenario, pick up edited code, and trust the user's release key.

#include <QObject>
#include <QProcess>

class BackendProcess : public QObject {
    Q_OBJECT
public:
    explicit BackendProcess(QObject *parent = nullptr);
    ~BackendProcess() override;

    void start(const QString &scenario, int port, double speed);
    void stop();
    bool running() const { return proc_.state() != QProcess::NotRunning; }
    QString demoUsersFile() const;  // throw-away credentials the backend writes (0600)

signals:
    void output(const QString &line);
    void ready(const QUrl &url);
    void stopped(int exitCode);

private:
    QProcess proc_;
    int port_ = 8766;
};
