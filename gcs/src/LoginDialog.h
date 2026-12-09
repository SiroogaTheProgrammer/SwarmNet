#pragma once
#include <QDialog>

class ApiClient;
class QLineEdit;
class QLabel;
class QComboBox;

class LoginDialog : public QDialog {
    Q_OBJECT
public:
    LoginDialog(ApiClient *api, const QString &demoFile, QWidget *parent = nullptr);

private:
    void fillDemo();
    void submit();

    ApiClient *api_;
    QString demoFile_;
    QLineEdit *url_, *user_, *password_, *code_, *cert_;
    QComboBox *demoRole_;
    QLabel *message_;
    QString demoSecret_;
};
