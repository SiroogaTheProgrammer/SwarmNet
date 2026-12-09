#pragma once
// A local language model that works the app through tools, behind the operator.
//
// It talks the OpenAI-compatible chat API that local servers expose (Ollama on :11434,
// llama.cpp `llama-server`, LM Studio on :1234, vLLM): POST <url>/v1/chat/completions with
// tool definitions. Nothing leaves the machine unless the URL points elsewhere.
//
// The model never acts directly. Each tool call becomes a terminal command line that the app
// runs through the same code path as a typed command, so role checks and the audit log apply.
// Commands that act (fly drones, approve tasks, start a simulation...) wait for the operator's
// y/n in the terminal unless auto-approve is on; declaring a drone lost always waits.

#include <QJsonArray>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QObject>
#include <QUrl>
#include <functional>

class Agent : public QObject {
    Q_OBJECT
public:
    struct ToolCall {
        QString id, name;
        QJsonObject args;
    };
    explicit Agent(QObject *parent = nullptr);

    void setEndpoint(const QUrl &url) { url_ = url; }
    QUrl endpoint() const { return url_; }
    void setModel(const QString &m) { model_ = m; }
    QString model() const { return model_; }
    bool busy() const { return busy_; }

    void ask(const QString &text);        // a new operator message; tools run, then a reply
    void toolResult(const QString &id, const QString &text);  // answer one pending tool call
    void cancel();
    void reset();                          // forget the conversation
    void listModels(std::function<void(const QStringList &models, const QString &error)> done);

    static QJsonArray tools();             // tool definitions sent to the model
    // Parses one chat-completions response: the assistant text and its tool calls.
    static bool parseResponse(const QJsonObject &resp, QString *text, QList<ToolCall> *calls, QString *error);
    // A tool call as the terminal command it stands for (empty if the call is malformed).
    static QString toCommand(const QString &name, const QJsonObject &args);

signals:
    void toolRequested(const Agent::ToolCall &call);  // answer with toolResult()
    void replied(const QString &text);
    void failed(const QString &error);
    void busyChanged(bool busy);

private:
    void send();
    void setBusy(bool b);

    QNetworkAccessManager net_;
    QUrl url_{QStringLiteral("http://127.0.0.1:11434")};
    QString model_{QStringLiteral("qwen2.5:7b-instruct")};
    QJsonArray messages_;
    QHash<QString, QString> pending_;  // tool call id -> result (empty while waiting)
    QStringList order_;
    bool busy_ = false;
    int rounds_ = 0;
    class QNetworkReply *reply_ = nullptr;
};

// The local model server's lifecycle, so the agent's model runs only while it is needed.
//
// ensure() makes it ready: if something already answers at the endpoint it is used as is
// ("external"); otherwise the app starts the server command itself: the operator's
// (`agent server <command>`), or `ollama serve` / nothing found. With Ollama it also checks the
// model is downloaded, and asks before pulling it (several GB). stop() shuts down a server the
// app started; for an external Ollama it only unloads the model from memory. A server the app
// started also stops after `idle` minutes without use, and when the app closes.
class QProcess;
class ModelServer : public QObject {
    Q_OBJECT
public:
    enum class State { Off, Starting, Pulling, Up, External, Failed };
    explicit ModelServer(QObject *parent = nullptr);
    ~ModelServer() override;

    void setEndpoint(const QUrl &url) { url_ = url; }
    void setModel(const QString &m) { model_ = m; }
    void setCommand(const QString &cmd) { command_ = cmd.trimmed(); }  // empty: find Ollama
    QString command() const { return command_; }
    QString resolvedCommand() const;  // what start() would run, or empty if nothing is installed
    void setIdleMinutes(int m);
    int idleMinutes() const { return idleMin_; }
    State state() const { return state_; }
    bool ours() const;  // started by the app (so stop() really stops it)
    bool ollama() const;
    QString stateText() const;

    // Ready the server; `done(ok, message)`. Calls made while it starts wait for the same outcome.
    void ensure(std::function<void(bool ok, const QString &message)> done);
    void pull(std::function<void(bool ok)> done);  // `ollama pull <model>`; lines arrive as pullLine
    void stop();
    void touch();  // the agent used it: restart the idle clock

signals:
    void stateChanged();
    void message(const QString &text, bool warning);
    void needsPull(const QString &model);  // the model is not downloaded: ask the operator, then pull()
    void pullLine(const QString &line);

private:
    void probe(std::function<void(bool up, const QStringList &models)> done);
    void setState(State s);
    void finishWaiters(bool ok, const QString &msg);
    void afterUp(const QStringList &models);

    QNetworkAccessManager net_;
    QUrl url_{QStringLiteral("http://127.0.0.1:11434")};
    QString model_, command_;
    QProcess *proc_ = nullptr;
    State state_ = State::Off;
    QList<std::function<void(bool, const QString &)>> waiters_;
    class QTimer *idle_ = nullptr, *poll_ = nullptr;
    int idleMin_ = 15, pollsLeft_ = 0;
    QString lastOutput_;
};
