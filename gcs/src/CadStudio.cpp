#include "CadStudio.h"
#include "FlightPose.h"
#include <QSet>

#include "Plate.h"
#include "Py.h"
#include "Theme.h"
#include "Viewer3D.h"

#include <QButtonGroup>
#include <QComboBox>
#include <QDate>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QQuaternion>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QSlider>
#include <QSplitter>
#include <QTextBrowser>
#include <QTimer>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <QVariantAnimation>

using namespace theme;

namespace {
QPushButton *button(const QString &text, const char *kind = "command", bool checkable = false) {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    b->setCheckable(checkable);
    b->setCursor(Qt::PointingHandCursor);
    return b;
}

// A floating capsule of tools over the viewport (segmented-control look): frosted, rounded, sentence case.
class Pill : public QWidget {
public:
    Pill() {
        setAttribute(Qt::WA_NoSystemBackground);
        row_ = new QHBoxLayout(this);
        row_->setContentsMargins(4, 4, 4, 4);
        row_->setSpacing(2);
        setStyleSheet(QStringLiteral(
            "QPushButton { background: transparent; border: 1px solid transparent; border-radius: 10px; padding: 5px 12px;"
            "  min-width: 0; color: #C3CDD8; font-size: 10pt; font-weight: 500; letter-spacing: 0; }"
            "QPushButton:hover { background: rgba(255,255,255,16); color: #F1F5F8; }"
            "QPushButton:pressed { background: rgba(255,255,255,26); }"
            "QPushButton:checked { background: rgba(255,255,255,30); border-color: rgba(255,255,255,24); color: #F6F9FB; }"
            "QPushButton:focus { border-color: transparent; }"
            "QPushButton::menu-indicator { image: none; width: 0; }"
            "QLabel#pillLabel { color: #AEB9C5; font-size: 10pt; padding: 0 6px; }"
            "QComboBox { background: rgba(255,255,255,14); border: none; border-radius: 9px; padding: 3px 8px; min-width: 34px; color: #F1F5F8; }"
            "QFrame#pillDivider { background: rgba(255,255,255,26); }"));
    }
    QPushButton *add(const QString &text, bool checkable = false) {
        auto *b = new QPushButton(text);
        b->setCheckable(checkable);
        b->setCursor(Qt::PointingHandCursor);
        b->setFocusPolicy(Qt::NoFocus);
        row_->addWidget(b);
        return b;
    }
    void addWidget(QWidget *w) { row_->addWidget(w); }
    void divider() {
        auto *d = new QFrame;
        d->setObjectName(QStringLiteral("pillDivider"));
        d->setFixedSize(1, 16);
        row_->addSpacing(4);
        row_->addWidget(d, 0, Qt::AlignVCenter);
        row_->addSpacing(4);
    }

protected:
    void paintEvent(QPaintEvent *) override {
        // the app's shared frosted capsule, so these match the top-bar chips
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
        paintPill(p, r, std::min<qreal>(kRadiusCard, r.height() / 2));
    }

private:
    QHBoxLayout *row_;
};

QTextBrowser *infoBox() {
    auto *t = new QTextBrowser;
    t->setOpenLinks(false);
    t->setFont(ui(10.5));
    t->document()->setDefaultStyleSheet(QStringLiteral(
        "table { border-collapse: collapse; } td, th { padding: 2px 10px 2px 0; } th { color: %1; text-align: left; font-weight: normal; }"
        "h3 { color: %1; font-size: 9pt; font-weight: normal; margin: 12px 0 4px 0; } .ok { color: %2; } .bad { color: %3; } .warn { color: %4; } .dim { color: %1; }")
        .arg(kDim.name(), kAcid.name(), kSignal.name(), kWarn.name()));
    return t;
}
QString num(double v, int prec = 2) { return QString::number(v, 'f', prec); }
QString esc(const QString &s) { return s.toHtmlEscaped(); }

// Text of the occurrence-th table with this header ("[[surface]]", "[fuselage]"): [start, end).
std::pair<int, int> tableSpan(const QString &text, const QString &header, int occurrence) {
    const QRegularExpression head(QStringLiteral("^%1\\s*$").arg(QRegularExpression::escape(header)), QRegularExpression::MultilineOption);
    auto it = head.globalMatch(text);
    int k = 0;
    while (it.hasNext()) {
        const auto m = it.next();
        if (k++ != occurrence) continue;
        const int start = int(m.capturedEnd());
        const QRegularExpression next(QStringLiteral("^\\["), QRegularExpression::MultilineOption);
        const auto n = next.match(text, start);
        return {start, n.hasMatch() ? int(n.capturedStart()) : int(text.size())};
    }
    return {-1, -1};
}

// Set `key = value` in that table, keeping a trailing comment; adds the line if it is missing.
QString setField(QString text, const QString &header, int occurrence, const QString &key, const QString &value) {
    const auto [start, end] = tableSpan(text, header, occurrence);
    if (start < 0) return text;
    QString block = text.mid(start, end - start);
    const QRegularExpression re(QStringLiteral("^(%1\\s*=\\s*)(\"[^\"]*\"|[^#\\n]*?)([ \\t]*(#[^\\n]*)?)$").arg(QRegularExpression::escape(key)),
                                QRegularExpression::MultilineOption);
    const auto m = re.match(block);
    if (m.hasMatch()) block.replace(m.capturedStart(), m.capturedLength(), m.captured(1) + value + m.captured(3));
    else block.prepend(QStringLiteral("\n%1 = %2").arg(key, value));
    return text.left(start) + block + text.mid(end);
}

QString groupTitle(const QString &g) {
    if (g == QStringLiteral("surfaces")) return QObject::tr("Surfaces");
    if (g == QStringLiteral("body")) return QObject::tr("Body");
    if (g == QStringLiteral("propulsion")) return QObject::tr("Propulsion");
    if (g == QStringLiteral("structure")) return QObject::tr("Structure");
    if (g == QStringLiteral("harness")) return QObject::tr("Wiring");
    return QObject::tr("Internals");
}
}  // namespace

CadStudio::CadStudio(QWidget *parent) : QWidget(parent) {
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(0, 0, 0, 0);
    auto *split = new QSplitter(Qt::Horizontal);
    split->setChildrenCollapsible(false);
    row->addWidget(split);

    // ---------------------------------------------------------------- left: model + parameters
    auto *left = new Plate(tr("Model"));
    left->setMinimumWidth(280);
    auto *pick = new QHBoxLayout;
    model_ = new QComboBox;
    rev_ = new QComboBox;
    rev_->setMinimumWidth(80);
    pick->addWidget(model_, 1);
    pick->addWidget(rev_);
    left->body()->addLayout(pick);
    auto *scroll = editorScroll_ = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *holder = new QWidget;
    editorBox_ = new QVBoxLayout(holder);
    editorBox_->setContentsMargins(0, 6, 6, 0);
    editorBox_->addStretch();
    scroll->setWidget(holder);
    left->body()->addWidget(scroll, 1);
    status_ = new QLabel(tr("Edit a value: the model re-meshes and re-analyses as you go."));
    status_->setObjectName(QStringLiteral("dim"));
    status_->setWordWrap(true);
    left->body()->addWidget(status_);
    auto *btns = new QHBoxLayout;
    reset_ = button(tr("Reset"), "secondary");
    save_ = button(tr("Save revision"));
    save_->setToolTip(tr("Write the edits as the next revision; existing revisions are never changed"));
    reset_->setEnabled(false);
    save_->setEnabled(false);
    btns->addWidget(reset_);
    btns->addWidget(save_, 1);
    left->body()->addLayout(btns);
    split->addWidget(left);

    // ---------------------------------------------------------------- centre: full-bleed viewport, floating tools
    view_ = new Viewer3D;
    view_->setMinimumWidth(420);
    auto *stage = new QGridLayout(view_);
    stage->setContentsMargins(14, 14, 14, 14);
    stage->setSpacing(8);

    auto *viewsPill = new Pill;
    const struct { const char *t; Viewer3D::View v; const char *tip; } views[] = {
        {QT_TR_NOOP("Iso"), Viewer3D::View::Iso, QT_TR_NOOP("Isometric view")},
        {QT_TR_NOOP("Top"), Viewer3D::View::Top, QT_TR_NOOP("Plan view")},
        {QT_TR_NOOP("Front"), Viewer3D::View::Front, QT_TR_NOOP("Front view")},
        {QT_TR_NOOP("Side"), Viewer3D::View::Side, QT_TR_NOOP("Side view")},
        {QT_TR_NOOP("Fit"), Viewer3D::View::Fit, QT_TR_NOOP("Frame the whole model")}};
    for (const auto &v : views) {
        auto *b = viewsPill->add(tr(v.t));
        b->setToolTip(tr(v.tip));
        const Viewer3D::View which = v.v;
        connect(b, &QPushButton::clicked, this, [this, which] { view_->setView(which); });
    }

    auto *modesPill = new Pill;
    auto *modes = new QButtonGroup(this);
    const char *modeNames[] = {QT_TR_NOOP("Shaded"), QT_TR_NOOP("Edges"), QT_TR_NOOP("X-ray")};
    for (int i = 0; i < 3; ++i) {
        modeBtn_[i] = modesPill->add(tr(modeNames[i]), true);
        modes->addButton(modeBtn_[i], i);
    }
    modeBtn_[0]->setChecked(true);
    connect(modes, &QButtonGroup::idClicked, this, [this](int id) { view_->setMode(Viewer3D::Mode(id)); });

    auto *toolsPill = new Pill;
    sectionBtn_ = toolsPill->add(tr("Section"), true);
    sectionBtn_->setToolTip(tr("Cut the model with a plane"));
    sectionAxis_ = new QComboBox;
    sectionAxis_->addItems({tr("X"), tr("Y"), tr("Z")});
    sectionAxis_->setToolTip(tr("Cut across x (fuselage stations), y (buttock lines) or z (waterlines)"));
    sectionPos_ = new QSlider(Qt::Horizontal);
    sectionPos_->setRange(0, 1000);
    sectionPos_->setValue(500);
    sectionPos_->setFixedWidth(90);
    sectionAxis_->setVisible(false);
    sectionPos_->setVisible(false);
    auto applySection = [this] {
        const bool on = sectionBtn_->isChecked();
        sectionAxis_->setVisible(on);
        sectionPos_->setVisible(on);
        view_->setSection(on, sectionAxis_->currentIndex(), sectionPos_->value() / 1000.0);
    };
    connect(sectionBtn_, &QPushButton::toggled, this, applySection);
    connect(sectionAxis_, &QComboBox::currentIndexChanged, this, applySection);
    connect(sectionPos_, &QSlider::valueChanged, this, applySection);
    toolsPill->addWidget(sectionAxis_);
    toolsPill->addWidget(sectionPos_);
    toolsPill->divider();
    markersBtn_ = toolsPill->add(tr("CG · NP"), true);
    markersBtn_->setToolTip(tr("Show the centre of gravity and the neutral point"));
    markersBtn_->setChecked(true);
    connect(markersBtn_, &QPushButton::toggled, view_, &Viewer3D::setMarkersVisible);
    wiringBtn_ = toolsPill->add(tr("Wiring"), true);
    wiringBtn_->setToolTip(tr("Show the generated wiring harness, power boards, ESCs and servos"));
    connect(wiringBtn_, &QPushButton::toggled, this, [this](bool on) {
        view_->setGroupVisible(QStringLiteral("harness"), on);
        if (on && !modeBtn_[2]->isChecked()) modeBtn_[2]->click();  // wires live inside the skin
    });
    auto *balanceBtn = toolsPill->add(tr("Balance"));
    balanceBtn->setToolTip(tr("Open this model, with your edits, on the balance bench"));
    connect(balanceBtn, &QPushButton::clicked, this, [this] {
        const QString toml = patched();
        if (!toml.isEmpty()) emit balanceRequested(toml, label_.isEmpty() ? code_ : label_);
    });
    toolsPill->divider();
    auto *exp = toolsPill->add(tr("Export"));
    auto *menu = new QMenu(exp);
    menu->addAction(tr("STL (millimetres, for slicing)"), this, [this] { exportAs(QStringLiteral("stl")); });
    menu->addAction(tr("OBJ"), this, [this] { exportAs(QStringLiteral("obj")); });
    menu->addAction(tr("glTF 2.0"), this, [this] { exportAs(QStringLiteral("gltf")); });
    exp->setMenu(menu);

    auto *defPill = new Pill;
    auto *defName = new QLabel(tr("Controls"));
    defName->setObjectName(QStringLiteral("pillLabel"));
    deflect_ = new QSlider(Qt::Horizontal);
    deflect_->setRange(-25, 25);
    deflect_->setValue(0);
    deflect_->setFixedWidth(170);
    deflect_->setToolTip(tr("Swing the control surfaces about their hinges: ailerons and elevons as for a roll, elevators, flaps and rudders together"));
    deflectLabel_ = new QLabel(QStringLiteral("0°"));
    deflectLabel_->setObjectName(QStringLiteral("pillLabel"));
    deflectLabel_->setMinimumWidth(34);
    deflectLabel_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    connect(deflect_, &QSlider::valueChanged, this, [this](int v) {
        view_->setDeflection(v);
        deflectLabel_->setText(QStringLiteral("%1°").arg(v));
    });
    connect(deflect_, &QSlider::sliderReleased, this, [this] {
        // spring back to neutral, as the sticks do
        auto *anim = new QVariantAnimation(this);
        anim->setStartValue(deflect_->value());
        anim->setEndValue(0);
        anim->setDuration(350);
        anim->setEasingCurve(QEasingCurve::OutCubic);
        connect(anim, &QVariantAnimation::valueChanged, this, [this](const QVariant &v) { deflect_->setValue(v.toInt()); });
        anim->start(QAbstractAnimation::DeleteWhenStopped);
    });
    actionsBtn_ = defPill->add(tr("Actions"));
    actionsBtn_->setToolTip(tr("Play a flight action: the surfaces deflect and the rotors spin as the flight controller would drive them"));
    actionsBtn_->setMenu(new QMenu(actionsBtn_));
    defPill->divider();
    defPill->addWidget(defName);
    defPill->addWidget(deflect_);
    defPill->addWidget(deflectLabel_);
    defPill->divider();
    auto *help = defPill->add(QStringLiteral("?"));
    help->setToolTip(tr("Drag to orbit · right-drag or shift-drag to pan · wheel to zoom at the cursor · click a part to select · double-click to focus"));

    // views and tools across the top; how it is drawn and the control deflection along the bottom
    stage->addWidget(viewsPill, 0, 0, Qt::AlignLeft | Qt::AlignTop);
    stage->addWidget(toolsPill, 0, 1, Qt::AlignRight | Qt::AlignTop);
    stage->addWidget(modesPill, 2, 0, Qt::AlignLeft | Qt::AlignBottom);
    for (QWidget *pill : {viewsPill, toolsPill, modesPill, defPill})  // never squeezed below their labels
        pill->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    stage->addWidget(defPill, 2, 1, Qt::AlignRight | Qt::AlignBottom);
    stage->setRowStretch(1, 1);
    stage->setColumnStretch(0, 1);
    stage->setColumnStretch(1, 1);
    split->addWidget(view_);

    // ---------------------------------------------------------------- right: parts + numbers
    auto *right = new QSplitter(Qt::Vertical);
    auto *partsPlate = new Plate(tr("Parts"));
    parts_ = new QTreeWidget;
    parts_->setHeaderHidden(true);
    parts_->setRootIsDecorated(true);
    parts_->setMinimumWidth(240);
    props_ = infoBox();
    props_->setMinimumHeight(70);
    // the tree takes the room; the selected part's numbers sit below it, resizable
    auto *partsSplit = new QSplitter(Qt::Vertical);
    partsSplit->setChildrenCollapsible(false);
    partsSplit->addWidget(parts_);
    partsSplit->addWidget(props_);
    partsSplit->setStretchFactor(0, 3);
    partsSplit->setStretchFactor(1, 1);
    partsPlate->body()->addWidget(partsSplit, 1);
    right->addWidget(partsPlate);
    auto *numPlate = new Plate(tr("Analysis"));
    numbers_ = infoBox();
    numPlate->body()->addWidget(numbers_);
    right->addWidget(numPlate);
    right->setStretchFactor(0, 3);
    right->setStretchFactor(1, 2);
    split->addWidget(right);
    split->setStretchFactor(0, 0);
    split->setStretchFactor(1, 1);
    split->setStretchFactor(2, 0);
    split->setSizes({300, 900, 300});

    showPart(QString());
    debounce_ = new QTimer(this);
    debounce_->setSingleShot(true);
    debounce_->setInterval(120);
    connect(debounce_, &QTimer::timeout, this, &CadStudio::remesh);

    connect(model_, &QComboBox::currentTextChanged, this, [this](const QString &c) {
        if (loading_ || c.isEmpty()) return;
        open(c, 0);
    });
    connect(rev_, &QComboBox::activated, this, [this] {
        if (!code_.isEmpty()) open(code_, rev_->currentData().toInt());
    });
    connect(reset_, &QPushButton::clicked, this, [this] {
        configNotes_.clear();
        if (original_ != pristine_) {
            adoptText(pristine_, false);
            return;
        }
        loading_ = true;
        for (Edit &e : edits_) {
            if (e.spin) e.spin->setValue(e.initial);
            if (e.combo) e.combo->setCurrentText(e.initialText);
        }
        loading_ = false;
        setDirty(false);
        remesh();
    });
    connect(save_, &QPushButton::clicked, this, &CadStudio::save);
    connect(view_, &Viewer3D::partClicked, this, [this](const QString &name) {
        showPart(name);
        for (QTreeWidgetItemIterator it(parts_); *it; ++it)
            if ((*it)->data(0, Qt::UserRole).toString() == name && !name.isEmpty()) parts_->setCurrentItem(*it);
    });
    connect(parts_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem *it) {
        if (!it) return;
        const QString name = it->data(0, Qt::UserRole).toString();
        if (name.isEmpty()) return;
        view_->select(name);
        showPart(name);
    });
    connect(parts_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem *it) {
        const QString name = it->data(0, Qt::UserRole).toString();
        const bool on = it->checkState(0) != Qt::Unchecked;
        if (name.isEmpty()) {  // a group row: apply to its children
            parts_->blockSignals(true);
            for (int i = 0; i < it->childCount(); ++i) {
                it->child(i)->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
                view_->setPartVisible(it->child(i)->data(0, Qt::UserRole).toString(), on);
            }
            parts_->blockSignals(false);
        } else {
            view_->setPartVisible(name, on);
        }
    });

    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("airfoils")}, [this](const QJsonDocument &doc, const QString &) {
        airfoils_ = doc.object().keys();
    });
}

void CadStudio::setModels(const QStringList &codes) {
    loading_ = true;
    const QString keep = code_.isEmpty() ? model_->currentText() : code_;
    model_->clear();
    model_->addItems(codes);
    if (codes.contains(keep)) model_->setCurrentText(keep);
    else model_->setCurrentIndex(-1);
    loading_ = false;
}

void CadStudio::open(const QString &code, int revision) {
    if (replaying()) stopReplay();
    code_ = code;
    revision_ = revision;
    label_.clear();
    loading_ = true;
    if (model_->currentText() != code) model_->setCurrentText(code);
    loading_ = false;
    status_->setText(tr("Loading %1…").arg(code));
    mesh_ = QJsonObject();
    opening_ = true;
    loadModel();
}

void CadStudio::openText(const QString &toml, const QString &label) {
    if (replaying()) stopReplay();
    code_.clear();
    revision_ = 0;
    label_ = label;
    original_ = pristine_ = toml;
    configNotes_.clear();
    opening_ = false;
    loading_ = true;
    model_->setCurrentIndex(-1);
    rev_->clear();
    rev_->addItem(tr("unsaved"));
    loading_ = false;
    mesh_ = QJsonObject();
    const int req = ++request_;
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("show"), QStringLiteral("--stdin")}, toml.toUtf8(),
                  [this, req](const QJsonDocument &doc, const QString &err) {
                      if (req != request_) return;
                      buildEditors(doc.object());
                      setDirty(false);
                      if (!err.isEmpty()) status_->setText(err);
                      remesh();
                  });
}

void CadStudio::loadModel() {
    QStringList args{QStringLiteral("show"), code_};
    if (revision_) args << QStringLiteral("--rev") << QString::number(revision_);
    const int req = ++request_;
    py::json(this, QStringLiteral("swarmnet.design"), args, [this, req](const QJsonDocument &doc, const QString &err) {
        if (req != request_) return;
        if (!err.isEmpty()) {
            status_->setText(err);
            return;
        }
        const QJsonObject m = doc.object();
        revision_ = m.value(QStringLiteral("revision")).toInt();
        QFile f(m.value(QStringLiteral("path")).toString());
        if (!f.open(QIODevice::ReadOnly)) {
            status_->setText(tr("cannot read %1").arg(f.fileName()));
            return;
        }
        original_ = pristine_ = QString::fromUtf8(f.readAll());
        configNotes_.clear();
        opening_ = false;
        // revisions of this model
        loading_ = true;
        rev_->clear();
        const QDir dir(fleetDir_ + QStringLiteral("/models/") + code_);
        for (const QString &n : dir.entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name)) {
            const int r = n.mid(4, 3).toInt();
            rev_->addItem(tr("rev %1").arg(r), r);
        }
        rev_->setCurrentIndex(rev_->findData(revision_));
        loading_ = false;
        buildEditors(m);
        setDirty(false);
        if (pendingOp_) {
            const auto op = std::move(pendingOp_);
            pendingOp_ = nullptr;
            op();  // its own re-mesh follows
            return;
        }
        remesh();
    });
}

void CadStudio::buildEditors(const QJsonObject &model) {
    delete editors_;
    edits_.clear();
    editors_ = new QWidget;
    auto *col = new QVBoxLayout(editors_);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(2);
    editorBox_->insertWidget(0, editors_);

    QLabel *heading = nullptr;
    auto section = [&](const QString &title, QWidget *action = nullptr) {
        auto *l = heading = new QLabel(title);
        l->setFont(ui(9.5, 600));
        l->setStyleSheet(QStringLiteral("color: %1; padding-top: 10px;").arg(kDim.name()));
        if (action) {
            auto *hr = new QHBoxLayout;
            hr->addWidget(l, 1);
            hr->addWidget(action, 0, Qt::AlignBottom);
            col->addLayout(hr);
        } else {
            col->addWidget(l);
        }
        auto *form = new QFormLayout;
        form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        form->setHorizontalSpacing(10);
        form->setVerticalSpacing(4);
        col->addLayout(form);
        return form;
    };
    auto spin = [&](QFormLayout *form, const QString &label, const QString &header, int occ, const QString &key, double value,
                    double lo, double hi, double step, int decimals, const QString &suffix) {
        auto *s = new QDoubleSpinBox;
        s->setRange(lo, hi);
        s->setDecimals(decimals);
        s->setSingleStep(step);
        s->setSuffix(suffix);
        s->setValue(value);
        s->setAccelerated(true);
        form->addRow(label, s);
        edits_.append({header, occ, key, s, nullptr, value, {}});
        connect(s, &QDoubleSpinBox::valueChanged, this, [this] {
            if (loading_) return;
            setDirty(true);
            debounce_->start();
        });
    };

    const QJsonArray surfaces = model.value(QStringLiteral("surfaces")).toArray();
    const bool winged = !surfaces.isEmpty() && model.value(QStringLiteral("type")).toString() != QStringLiteral("multirotor");
    if (winged) {
        // the configuration: add a surface sized by the textbook tail volumes, size the tails
        auto *form = section(tr("Configuration"));
        auto *row = new QHBoxLayout;
        row->setSpacing(4);
        auto *addBtn = button(tr("Add surface"), "secondary");
        auto *addMenu = new QMenu(addBtn);
        const std::pair<const char *, QString> kinds[] = {
            {QT_TR_NOOP("Stabiliser (horizontal tail)"), QStringLiteral("htail")},
            {QT_TR_NOOP("Fin (vertical tail)"), QStringLiteral("fin")},
            {QT_TR_NOOP("V-tail (in place of stab and fin)"), QStringLiteral("vtail")},
            {QT_TR_NOOP("Canard"), QStringLiteral("canard")},
            {QT_TR_NOOP("Winglets"), QStringLiteral("winglets")},
        };
        for (const auto &[label, kind] : kinds)
            addMenu->addAction(tr(label), this, [this, kind] { configure({QStringLiteral("--add"), kind}, tr("Adding a %1…").arg(kind)); });
        addBtn->setMenu(addMenu);
        addBtn->setToolTip(tr("Sized for the textbook tail volumes against this wing, with an estimated mass (weigh it)"));
        auto *sizeBtn = button(tr("Size tails"), "secondary");
        auto *sizeMenu = new QMenu(sizeBtn);
        sizeMenu->addAction(tr("To the textbook volumes (V_h 0.45, V_v 0.035)"), this, [this] {
            configure({QStringLiteral("--vh"), QStringLiteral("0.45"), QStringLiteral("--vv"), QStringLiteral("0.035")}, tr("Sizing the tails…"));
        });
        for (int pct : {8, 10, 15})
            sizeMenu->addAction(tr("Stab for a %1 % static margin").arg(pct), this, [this, pct] {
                configure({QStringLiteral("--margin"), QString::number(pct)}, tr("Sizing the stab through the vortex lattice…"));
            });
        sizeBtn->setMenu(sizeMenu);
        // tune: the synthesis optimiser on this design (span, chord, stab, battery station)
        auto *tuneBtn = button(tr("Tune"), "secondary");
        auto *tuneMenu = new QMenu(tuneBtn);
        const std::pair<const char *, QString> goals[] = {
            {QT_TR_NOOP("For endurance"), QStringLiteral("endurance")},
            {QT_TR_NOOP("For range"), QStringLiteral("range")},
            {QT_TR_NOOP("For best glide (L/D)"), QStringLiteral("glide")},
            {QT_TR_NOOP("For the lowest stall speed"), QStringLiteral("stall")},
        };
        for (const auto &[label, goal] : goals)
            tuneMenu->addAction(tr(label), this, [this, goal] {
                configure({QStringLiteral("tune"), QStringLiteral("--objective"), goal}, tr("Tuning for %1 through the vortex lattice (about a minute at most)…").arg(goal));
            });
        tuneBtn->setMenu(tuneMenu);
        tuneBtn->setToolTip(tr("Optimise wing span and chord, stab area and battery station for one figure, "
                               "keeping a 5–15 % static margin, today's stall speed and half the weathercock stability"));
        row->addWidget(addBtn);
        row->addWidget(sizeBtn);
        row->addStretch();
        form->addRow(row);
        auto *row2 = new QHBoxLayout;
        row2->setSpacing(4);
        row2->addWidget(tuneBtn);
        row2->addStretch();
        form->addRow(row2);
    }
    for (int i = 0; i < surfaces.size(); ++i) {
        const QJsonObject s = surfaces[i].toObject();
        const bool vertical = s.value(QStringLiteral("vertical")).toBool();
        const QString role = s.value(QStringLiteral("role")).toString();
        QString title = s.value(QStringLiteral("name")).toString();
        if (!title.isEmpty()) title[0] = title[0].toUpper();
        QPushButton *rm = nullptr;
        if (winged && !(role == QStringLiteral("wing") && i == 0)) {
            rm = button(tr("Remove"), "secondary");
            rm->setToolTip(tr("Remove %1 and its estimated mass").arg(s.value(QStringLiteral("name")).toString()));
            connect(rm, &QPushButton::clicked, this, [this, i, title] { configure({QStringLiteral("--remove"), QString::number(i + 1)}, tr("Removing %1…").arg(title)); });
        }
        auto *form = section(title, rm);
        const QString h = QStringLiteral("[[surface]]");
        auto v = [&](const char *k) { return s.value(QLatin1String(k)).toDouble(); };
        spin(form, vertical ? tr("Height") : tr("Span"), h, i, QStringLiteral("span"), v("span"), 0.02, 6, 0.01, 3, tr(" m"));
        spin(form, tr("Root chord"), h, i, QStringLiteral("root_chord"), v("root_chord"), 0.01, 2, 0.005, 3, tr(" m"));
        spin(form, tr("Tip chord"), h, i, QStringLiteral("tip_chord"), v("tip_chord"), 0.0, 2, 0.005, 3, tr(" m"));
        spin(form, tr("Sweep (LE)"), h, i, QStringLiteral("sweep_deg"), v("sweep_deg"), -30, 70, 0.5, 1, tr("°"));
        if (!vertical) spin(form, tr("Dihedral"), h, i, QStringLiteral("dihedral_deg"), v("dihedral_deg"), -15, 30, 0.5, 1, tr("°"));
        if (role == QStringLiteral("wing")) spin(form, tr("Twist (tip)"), h, i, QStringLiteral("twist_deg"), v("twist_deg"), -12, 6, 0.25, 2, tr("°"));
        spin(form, tr("Incidence"), h, i, QStringLiteral("incidence_deg"), v("incidence_deg"), -10, 10, 0.25, 2, tr("°"));
        spin(form, tr("Station x"), h, i, QStringLiteral("x"), v("x"), -2, 5, 0.005, 3, tr(" m"));
        if (!airfoils_.isEmpty()) {
            auto *c = new QComboBox;
            c->addItems(airfoils_);
            const QString cur = s.value(QStringLiteral("airfoil")).toString();
            c->setCurrentText(cur);
            form->addRow(tr("Airfoil"), c);
            edits_.append({h, i, QStringLiteral("airfoil"), nullptr, c, 0, cur});
            connect(c, &QComboBox::currentTextChanged, this, [this] {
                if (loading_) return;
                setDirty(true);
                debounce_->start();
            });
        }
    }
    const QJsonObject fus = model.value(QStringLiteral("fuselage")).toObject();
    if (!fus.isEmpty()) {
        auto *form = section(tr("Fuselage"));
        const QString h = QStringLiteral("[fuselage]");
        spin(form, tr("Length"), h, 0, QStringLiteral("length"), fus.value(QStringLiteral("length")).toDouble(), 0.05, 5, 0.01, 3, tr(" m"));
        spin(form, tr("Width"), h, 0, QStringLiteral("width"), fus.value(QStringLiteral("width")).toDouble(), 0.01, 1, 0.005, 3, tr(" m"));
        spin(form, tr("Nose x"), h, 0, QStringLiteral("x"), fus.value(QStringLiteral("x")).toDouble(), -2, 2, 0.005, 3, tr(" m"));
    }
    const QJsonArray discs = model.value(QStringLiteral("discs")).toArray();
    if (!discs.isEmpty()) {
        // where the analyses put the prop (stated, or worked out from the motor); an edit states it
        const QJsonObject d = discs[0].toObject();
        const QJsonObject pr = model.value(QStringLiteral("propulsion")).toObject();
        auto *form = section(discs.size() > 1 ? tr("Propulsion (%1 props)").arg(discs.size()) : tr("Propulsion"));
        const QString h = QStringLiteral("[propulsion]");
        auto v = [&](const QJsonObject &o, const char *k) { return o.value(QLatin1String(k)).toDouble(); };
        spin(form, tr("Prop station x"), h, 0, QStringLiteral("x"), v(d, "x"), -2, 5, 0.005, 3, tr(" m"));
        spin(form, tr("Prop height z"), h, 0, QStringLiteral("z"), v(d, "z"), -1, 1, 0.005, 3, tr(" m"));
        spin(form, tr("Prop diameter"), h, 0, QStringLiteral("diameter_m"), v(d, "diameter") * 1000, 50, 1500, 5, 0, tr(" mm"));
        edits_.last().scale = 1000;
        spin(form, tr("Down thrust"), h, 0, QStringLiteral("down_thrust_deg"), v(pr, "down_thrust_deg"), -10, 10, 0.5, 1, tr("°"));
        spin(form, tr("Right thrust"), h, 0, QStringLiteral("right_thrust_deg"), v(pr, "right_thrust_deg"), -10, 10, 0.5, 1, tr("°"));
        spin(form, tr("Static thrust"), h, 0, QStringLiteral("static_thrust_n"), v(pr, "static_thrust_n"), 0.1, 500, 0.5, 1, tr(" N"));
        spin(form, tr("Max power"), h, 0, QStringLiteral("max_power_w"), v(pr, "max_power_w"), 1, 20000, 10, 0, tr(" W"));
    }
    const QJsonObject bat = model.value(QStringLiteral("battery")).toObject();
    if (!bat.isEmpty()) {
        auto *form = section(tr("Battery (moves the CG)"));
        spin(form, tr("Station x"), QStringLiteral("[battery]"), 0, QStringLiteral("x"), bat.value(QStringLiteral("x")).toDouble(), -2, 5, 0.005, 3, tr(" m"));
    }
    if (winged) {
        // the mission it is for ([mission], design/requirements.py): checked under the analysis,
        // held as constraints by Tune
        const QJsonObject mis = model.value(QStringLiteral("mission")).toObject();
        if (mis.isEmpty()) {
            auto *form = section(tr("Mission"));
            auto *hold = button(tr("Hold it to today's figures"), "secondary");
            hold->setToolTip(tr("Record a mission (endurance, stall speed, span, climb, payload) that this design meets "
                                "today: the analysis then checks every edit against it and Tune keeps to it"));
            connect(hold, &QPushButton::clicked, this, [this] {
                configure({QStringLiteral("mission"), QStringLiteral("--from-design")}, tr("Setting the mission…"));
            });
            auto *row = new QHBoxLayout;
            row->addWidget(hold);
            row->addStretch();
            form->addRow(row);
        } else {
            auto *drop = button(tr("Remove"), "secondary");
            drop->setToolTip(tr("Remove the mission from this revision"));
            connect(drop, &QPushButton::clicked, this, [this] {
                configure({QStringLiteral("mission"), QStringLiteral("--clear")}, tr("Removing the mission…"));
            });
            auto *form = section(tr("Mission (what it is for)"), drop);
            const QString h = QStringLiteral("[mission]");
            auto mv = [&](const char *k) { return mis.value(QLatin1String(k)).toDouble(); };
            spin(form, tr("Payload"), h, 0, QStringLiteral("payload_kg"), mv("payload_kg"), 0, 100, 0.01, 2, tr(" kg"));
            spin(form, tr("Endurance"), h, 0, QStringLiteral("endurance_min"), mv("endurance_min"), 0, 2000, 5, 0, tr(" min"));
            spin(form, tr("Range"), h, 0, QStringLiteral("range_km"), mv("range_km"), 0, 5000, 1, 0, tr(" km"));
            spin(form, tr("Cruise (0: loiter)"), h, 0, QStringLiteral("v_cruise_mps"), mv("v_cruise_mps"), 0, 100, 0.5, 1, tr(" m/s"));
            spin(form, tr("Stall at most"), h, 0, QStringLiteral("v_stall_max_mps"), mv("v_stall_max_mps"), 3.5, 60, 0.5, 1, tr(" m/s"));
            spin(form, tr("Span at most"), h, 0, QStringLiteral("max_span_m"), mv("max_span_m"), 0.1, 50, 0.05, 2, tr(" m"));
            spin(form, tr("Climb"), h, 0, QStringLiteral("climb_mps"), mv("climb_mps"), 0, 50, 0.5, 1, tr(" m/s"));
        }
    }
    if (winged) {
        // landing gear: lay one out, or move the legs of the one it has
        auto *form = section(tr("Landing gear"));
        gearSection_ = heading;
        auto *row = new QHBoxLayout;
        row->setSpacing(4);
        const std::pair<const char *, QString> kinds[] = {
            {QT_TR_NOOP("Tricycle"), QStringLiteral("tricycle")},
            {QT_TR_NOOP("Tail-dragger"), QStringLiteral("taildragger")},
            {QT_TR_NOOP("None"), QStringLiteral("none")},
        };
        for (const auto &[label, kind] : kinds) {
            auto *b = button(tr(label), "secondary");
            b->setToolTip(kind == QStringLiteral("none") ? tr("Remove the landing gear: it lands on its belly")
                                                         : tr("Lay out a %1 gear for this aircraft: tip-back, nose-over and overturn angles, "
                                                              "prop and belly clearance, wheel sizes from its weight")
                                                               .arg(tr(label).toLower()));
            connect(b, &QPushButton::clicked, this, [this, kind] { layoutGear(kind); });
            row->addWidget(b);
        }
        form->addRow(row);
        const QJsonArray gear = model.value(QStringLiteral("gear")).toArray();
        if (gear.isEmpty()) {
            auto *l = new QLabel(tr("None: it lands on its belly. Lay one out to fly take-offs and landings on wheels."));
            l->setObjectName(QStringLiteral("dim"));
            l->setWordWrap(true);
            form->addRow(l);
        }
        const QString h = QStringLiteral("[[gear]]");
        for (int i = 0; i < gear.size(); ++i) {
            const QJsonObject g = gear[i].toObject();
            auto v = [&](const char *k) { return g.value(QLatin1String(k)).toDouble(); };
            QString name = g.value(QStringLiteral("name")).toString();
            if (!name.isEmpty()) name[0] = name[0].toUpper();
            auto *l = new QLabel(name);
            l->setObjectName(QStringLiteral("dim"));
            form->addRow(l);
            spin(form, tr("Station x"), h, i, QStringLiteral("x"), v("x"), -2, 5, 0.005, 3, tr(" m"));
            spin(form, tr("Axle height z"), h, i, QStringLiteral("z"), v("z"), -2, 1, 0.005, 3, tr(" m"));
            if (v("y") > 0) spin(form, tr("Half-track y"), h, i, QStringLiteral("y"), v("y"), 0.005, 3, 0.005, 3, tr(" m"));
            spin(form, tr("Wheel"), h, i, QStringLiteral("wheel_m"), v("wheel_m") * 1000, 10, 400, 5, 0, tr(" mm"));
            edits_.last().scale = 1000;
        }
    }
    if (surfaces.isEmpty()) {
        auto *l = new QLabel(tr("No editable fields: save it from Synthesize first to edit it here."));
        l->setObjectName(QStringLiteral("dim"));
        l->setWordWrap(true);
        col->addWidget(l);
    }
}

QString CadStudio::patched() const {
    QString text = original_;
    for (const Edit &e : edits_) {
        QString value;
        if (e.spin) {
            if (std::abs(e.spin->value() - e.initial) < 1e-12) continue;
            value = QString::number(e.spin->value() / e.scale, 'g', 8);
            if (!value.contains(QLatin1Char('.')) && !value.contains(QLatin1Char('e'))) value += QStringLiteral(".0");
        } else if (e.combo) {
            if (e.combo->currentText() == e.initialText) continue;
            value = QLatin1Char('"') + e.combo->currentText() + QLatin1Char('"');
        }
        text = setField(text, e.header, e.occurrence, e.key, value);
    }
    return text;
}

void CadStudio::remesh() {
    if (original_.isEmpty()) return;
    const int req = ++request_;
    const bool keep = !mesh_.isEmpty();
    status_->setText(dirty_ ? tr("Re-meshing and re-analysing…") : tr("Meshing…"));
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("mesh"), QStringLiteral("--stdin"), QStringLiteral("--analyse"), QStringLiteral("--harness")},
                  patched().toUtf8(), [this, req, keep](const QJsonDocument &doc, const QString &err) {
                      if (req != request_) return;  // a newer edit is on its way
                      if (!err.isEmpty()) {
                          status_->setText(tr("Cannot build this: %1").arg(err));
                          status_->setStyleSheet(QStringLiteral("color: %1;").arg(kSignal.name()));
                          return;
                      }
                      status_->setStyleSheet(QString());
                      showMesh(doc.object(), keep);
                  });
}

void CadStudio::adoptText(const QString &toml, bool dirty, bool showGear) {
    original_ = toml;
    const int req = ++request_;
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("show"), QStringLiteral("--stdin")}, toml.toUtf8(),
                  [this, req, dirty, showGear](const QJsonDocument &doc, const QString &err) {
                      if (req != request_) return;
                      if (!err.isEmpty()) {
                          status_->setText(err);
                          return;
                      }
                      buildEditors(doc.object());
                      setDirty(dirty);
                      remesh();
                      if (showGear)  // once the new editors are laid out: the gear's heading at the top
                          QTimer::singleShot(0, this, [this] {
                              if (gearSection_) editorScroll_->verticalScrollBar()->setValue(gearSection_->mapTo(editorScroll_->widget(), QPoint()).y() - 4);
                          });
                  });
}

void CadStudio::whenLoaded(const QString &code, int revision, std::function<void()> op) {
    const bool here = code.isEmpty() || (code == code_ && (revision == 0 || revision == revision_));
    pendingOp_ = nullptr;
    if (here && !opening_ && !original_.isEmpty()) {
        op();
        return;
    }
    pendingOp_ = std::move(op);  // run when its text arrives
    if (!here) open(code, revision);
}

void CadStudio::layoutGearFor(const QString &code, const QString &kind, int revision) {
    whenLoaded(code, revision, [this, kind] { layoutGear(kind); });
}

void CadStudio::configureFor(const QString &code, const QStringList &args, int revision) {
    whenLoaded(code, revision, [this, args] { configure(args, tr("Changing the configuration…")); });
}

void CadStudio::configure(const QStringList &args, const QString &busy) {
    if (original_.isEmpty()) return;
    const int req = ++request_;
    status_->setText(busy);
    // `tune ...` runs the optimiser and `mission ...` edits the [mission], instead of `configure`
    const bool other = !args.isEmpty() && (args.first() == QStringLiteral("tune") || args.first() == QStringLiteral("mission"));
    const QString command = other ? args.first() : QStringLiteral("configure");
    const QStringList rest = other ? args.mid(1) : args;
    py::jsonInput(this, QStringLiteral("swarmnet.design"), QStringList{command, QStringLiteral("--stdin"), QStringLiteral("--json")} + rest,
                  patched().toUtf8(), [this, req](const QJsonDocument &doc, const QString &err) {
                      if (req != request_) return;
                      const QJsonObject o = doc.object();
                      const QString toml = o.value(QStringLiteral("toml")).toString();
                      QStringList notes;
                      for (const QJsonValue &n : o.value(QStringLiteral("notes")).toArray()) notes << n.toString();
                      if (!err.isEmpty() || toml.isEmpty()) {
                          status_->setText(!err.isEmpty() ? err.section(QLatin1Char('\n'), -1)
                                           : notes.isEmpty() ? tr("Nothing to change") : notes.join(QStringLiteral("; ")));
                          status_->setStyleSheet(QStringLiteral("color: %1;").arg(kSignal.name()));
                          return;
                      }
                      status_->setStyleSheet(QString());
                      const QString verdict = o.value(QStringLiteral("certificate")).toString();
                      if (!verdict.isEmpty()) notes << tr("optimiser: %1").arg(verdict);
                      configNotes_ = notes.join(QStringLiteral("; "));
                      adoptText(toml, toml != pristine_);
                  });
}

void CadStudio::layoutGear(const QString &kind) {
    if (original_.isEmpty()) return;
    const int req = ++request_;
    status_->setText(kind == QStringLiteral("none") ? tr("Removing the landing gear…") : tr("Laying out the landing gear…"));
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("gear"), QStringLiteral("--stdin"), QStringLiteral("--layout"), kind},
                  patched().toUtf8(), [this, req](const QJsonDocument &doc, const QString &err) {
                      if (req != request_) return;
                      const QString toml = doc.object().value(QStringLiteral("toml")).toString();
                      if (!err.isEmpty() || toml.isEmpty()) {
                          status_->setText(tr("Cannot lay out the gear: %1").arg(err.isEmpty() ? tr("no result") : err));
                          status_->setStyleSheet(QStringLiteral("color: %1;").arg(kSignal.name()));
                          return;
                      }
                      status_->setStyleSheet(QString());
                      adoptText(toml, toml != pristine_, true);
                  });
}

QString CadStudio::displayName() const {
    QString n = code_.isEmpty() ? (label_.isEmpty() ? tr("no aircraft") : label_ + tr(" · unsaved")) : tr("%1 rev %2").arg(code_).arg(revision_);
    if (dirty_) n += tr(" · edited");
    return n;
}

void CadStudio::setPickerVisible(bool on) {
    model_->setVisible(on);
    rev_->setVisible(on);
}

void CadStudio::showMesh(const QJsonObject &mesh, bool keepCamera) {
    mesh_ = mesh;
    view_->setMesh(mesh, keepCamera);
    if (wiringBtn_) view_->setGroupVisible(QStringLiteral("harness"), wiringBtn_->isChecked());
    fillParts();
    showAnalysis();
    // the actions this aircraft can do (`actuate` in the mesh JSON); a new mesh starts neutral
    shownDefl_.clear();
    view_->setActuation({}, {});
    QMenu *am = actionsBtn_->menu();
    am->clear();
    const QJsonObject acts = mesh.value(QStringLiteral("actions")).toObject();
    for (auto it = acts.begin(); it != acts.end(); ++it) {
        QString label = it.key();
        label.replace(QLatin1Char('_'), QLatin1Char(' '));
        label[0] = label[0].toUpper();
        const QJsonObject act = it.value().toObject();
        am->addAction(label, this, [this, act] { playAction(act); });
    }
    actionsBtn_->setEnabled(!acts.isEmpty());
    if (!pendingAction_.isEmpty()) {
        playAction(pendingAction_);
        pendingAction_ = {};
    }
    const QJsonObject st = mesh.value(QStringLiteral("stats")).toObject();
    QString what = label_.isEmpty() ? QStringLiteral("%1 rev %2").arg(code_).arg(revision_) : label_;
    status_->setText(tr("%1%2 · %3 parts · %4 triangles · %5")
                         .arg(what, dirty_ ? tr(" (edited)") : QString())
                         .arg(st.value(QStringLiteral("parts")).toInt())
                         .arg(st.value(QStringLiteral("triangles")).toInt())
                         .arg(st.value(QStringLiteral("closed")).toBool() ? tr("all solids closed") : tr("open surfaces")));
    if (!view_->selected().isEmpty()) showPart(view_->selected());
    emit aircraftChanged();
}

QString CadStudio::resolvePart(const QString &name) const {
    QSet<QString> names;
    for (const QJsonValue &pv : mesh_.value(QStringLiteral("parts")).toArray())
        names.insert(pv.toObject().value(QStringLiteral("name")).toString());
    if (names.contains(name)) return name;
    QString n = name;
    n.replace(QStringLiteral("(L)"), QStringLiteral("(left)")).replace(QStringLiteral("(R)"), QStringLiteral("(right)"));
    if (names.contains(n)) return n;
    const QString rest = n.section(QLatin1Char(' '), 1);  // "wing aileron (left)" -> "aileron (left)"
    return names.contains(rest) ? rest : QString();
}

void CadStudio::playActionFor(const QString &code, const QJsonObject &action) {
    if (code.isEmpty() || (code == code_ && label_.isEmpty() && !mesh_.isEmpty())) {
        playAction(action);
        return;
    }
    pendingAction_ = action;
    open(code);
}

void CadStudio::playAction(const QJsonObject &action) {
    if (replaying()) stopReplay();
    QHash<QString, double> target, throttle;
    const QJsonObject sf = action.value(QStringLiteral("surfaces")).toObject();
    for (auto it = sf.begin(); it != sf.end(); ++it) {
        const QString part = resolvePart(it.key());
        if (!part.isEmpty()) target.insert(part, it.value().toDouble());
    }
    const QJsonObject mp = action.value(QStringLiteral("motor_parts")).toObject();
    const QJsonObject mo = action.value(QStringLiteral("motors")).toObject();
    for (auto it = mo.begin(); it != mo.end(); ++it) {
        const QString part = resolvePart(mp.contains(it.key()) ? mp.value(it.key()).toString() : it.key());
        if (!part.isEmpty() && it.value().toDouble() > 0) throttle.insert(part, it.value().toDouble());
    }
    // ease the surfaces from where they are to the target; the rotors change at once
    const QHash<QString, double> from = shownDefl_;
    QSet<QString> keys(target.keyBegin(), target.keyEnd());
    for (auto it = from.begin(); it != from.end(); ++it) keys.insert(it.key());
    if (actionAnim_) actionAnim_->stop();
    actionAnim_ = new QVariantAnimation(this);
    actionAnim_->setStartValue(0.0);
    actionAnim_->setEndValue(1.0);
    actionAnim_->setDuration(400);
    actionAnim_->setEasingCurve(QEasingCurve::InOutCubic);
    connect(actionAnim_, &QVariantAnimation::valueChanged, this, [this, from, target, keys, throttle](const QVariant &v) {
        const double t = v.toDouble();
        QHash<QString, double> now;
        for (const QString &k : keys) {
            const double x = from.value(k) + (target.value(k) - from.value(k)) * t;
            if (x != 0) now.insert(k, x);
        }
        shownDefl_ = now;
        view_->setActuation(now, throttle);
    });
    actionAnim_->start(QAbstractAnimation::DeleteWhenStopped);
}

bool CadStudio::replaying() const { return replayTimer_ && replayTimer_->isActive(); }

void CadStudio::stopReplay() {
    if (replayTimer_) replayTimer_->stop();
    replay_ = {};
    view_->clearPose();
}

void CadStudio::replayFlight(const QJsonObject &run, const QString &title) {
    const QJsonArray t = run.value(QStringLiteral("t")).toArray();
    if (t.size() < 2 || mesh_.isEmpty()) return;
    if (actionAnim_) actionAnim_->stop();
    shownDefl_.clear();
    replay_ = run;
    replayTitle_ = title;
    if (!replayTimer_) {
        replayTimer_ = new QTimer(this);
        replayTimer_->setInterval(16);
        connect(replayTimer_, &QTimer::timeout, this, &CadStudio::replayFrame);
    }
    replayStartMs_ = QDateTime::currentMSecsSinceEpoch();
    replayTimer_->start();
    replayFrame();
}

void CadStudio::replayFrame() {
    const QJsonArray t = replay_.value(QStringLiteral("t")).toArray();
    if (t.size() < 2) return stopReplay();
    const QJsonObject s = replay_.value(QStringLiteral("series")).toObject();
    const double end = t.last().toDouble();
    const double now = (QDateTime::currentMSecsSinceEpoch() - replayStartMs_) / 1000.0;
    if (now > end + 2.0) return stopReplay();
    const double at = std::min(now, end);
    // the sample at or before `at`, and how far towards the next
    qsizetype i = 0;
    while (i + 2 < t.size() && t[i + 1].toDouble() <= at) ++i;
    const double t0 = t[i].toDouble(), t1 = t[i + 1].toDouble();
    const double f = t1 > t0 ? std::clamp((at - t0) / (t1 - t0), 0.0, 1.0) : 0.0;
    auto val = [&](const char *key) {
        const QJsonArray a = s.value(QLatin1String(key)).toArray();
        if (a.size() <= i + 1) return a.isEmpty() ? 0.0 : a.last().toDouble();
        return a[i].toDouble() + f * (a[i + 1].toDouble() - a[i].toDouble());
    };
    // heading relative to the start, so the model begins as it stands on the screen; the
    // angles themselves are not interpolated across a wrap
    const QJsonArray psi = s.value(QStringLiteral("psi")).toArray();
    const double psi0 = psi.isEmpty() ? 0.0 : psi.first().toDouble();
    const double yaw = psi.size() > i ? psi[f < 0.5 ? i : std::min(i + 1, psi.size() - 1)].toDouble() - psi0 : 0.0;
    const double phi = val("phi"), theta = val("theta");
    const QQuaternion q = flightpose::bodyToEarth(yaw, theta, phi);
    // height: on the floor grid at rest (where a landing ends, or a take-off starts), up to a
    // metre above it in the air
    const QJsonArray alt = s.value(QStringLiteral("alt")).toArray();
    const QJsonObject td = replay_.value(QStringLiteral("touchdown")).toObject();
    const bool takeoff = !replay_.value(QStringLiteral("takeoff")).toObject().isEmpty();
    const double ground = alt.isEmpty() ? val("alt") - 1.0
                          : takeoff     ? alt.first().toDouble()
                          : td.isEmpty() ? val("alt") - 1.0
                                         : alt.last().toDouble();
    const float lift = float(std::clamp(val("alt") - ground, 0.0, 1.0));
    const QJsonArray cg = mesh_.value(QStringLiteral("markers")).toObject().value(QStringLiteral("cg")).toArray();
    const QVector3D pivot = cg.size() == 3 ? QVector3D(float(cg[0].toDouble()), float(cg[1].toDouble()), float(cg[2].toDouble())) : QVector3D();
    view_->setPose(q, pivot, lift);
    view_->setChannels({{QStringLiteral("elevator"), val("elevator")}, {QStringLiteral("aileron"), val("aileron")}, {QStringLiteral("rudder"), val("rudder")}},
                       val("throttle"));
    view_->setHud(tr("%1 · %2 s · %3 m/s · height %4 m · α %5° · bank %6°")
                      .arg(replayTitle_, QString::number(at, 'f', 1), QString::number(val("v"), 'f', 1), QString::number(val("alt"), 'f', 1),
                           QString::number(val("alpha"), 'f', 0), QString::number(phi, 'f', 0)));
}

void CadStudio::fillParts() {
    parts_->blockSignals(true);
    const QString sel = view_->selected();
    parts_->clear();
    QMap<QString, QTreeWidgetItem *> groups;
    for (const QJsonValue &pv : mesh_.value(QStringLiteral("parts")).toArray()) {
        const QJsonObject p = pv.toObject();
        const QString g = p.value(QStringLiteral("group")).toString();
        if (!groups.contains(g)) {
            auto *gi = new QTreeWidgetItem(parts_, {groupTitle(g)});
            gi->setFlags(gi->flags() | Qt::ItemIsUserCheckable);
            gi->setCheckState(0, Qt::Checked);
            gi->setFont(0, ui(9.5, 600));
            gi->setForeground(0, kDim);
            gi->setExpanded(true);
            groups[g] = gi;
        }
        const QString name = p.value(QStringLiteral("name")).toString();
        auto *it = new QTreeWidgetItem(groups[g], {name});
        it->setData(0, Qt::UserRole, name);
        it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
        it->setCheckState(0, view_->partVisible(name) ? Qt::Checked : Qt::Unchecked);
        if (!p.value(QStringLiteral("note")).toString().isEmpty()) it->setToolTip(0, p.value(QStringLiteral("note")).toString());
        if (name == sel) parts_->setCurrentItem(it);
    }
    parts_->blockSignals(false);
}

void CadStudio::showPart(const QString &name) {
    if (name.isEmpty()) {
        props_->setHtml(QStringLiteral("<span class='dim'>%1</span>").arg(tr("Click a part to see its size, volume and section.")));
        return;
    }
    for (const QJsonValue &pv : mesh_.value(QStringLiteral("parts")).toArray()) {
        const QJsonObject p = pv.toObject();
        if (p.value(QStringLiteral("name")).toString() != name) continue;
        const QJsonObject meta = p.value(QStringLiteral("meta")).toObject();
        const QJsonArray c = p.value(QStringLiteral("centroid")).toArray();
        QString h = QStringLiteral("<b>%1</b> <span class='dim'>%2</span><table>").arg(esc(name), p.value(QStringLiteral("kind")).toString());
        auto row = [&](const QString &k, const QString &v) { h += QStringLiteral("<tr><th>%1</th><td>%2</td></tr>").arg(k, v); };
        row(tr("Surface area"), num(p.value(QStringLiteral("area_m2")).toDouble() * 1e4, 0) + tr(" cm²"));
        row(tr("Volume"), num(p.value(QStringLiteral("volume_m3")).toDouble() * 1e6, 1) + tr(" cm³"));
        if (c.size() == 3) row(tr("Centroid"), QStringLiteral("x %1  y %2  z %3 mm").arg(num(c[0].toDouble() * 1000, 0), num(c[1].toDouble() * 1000, 0), num(c[2].toDouble() * 1000, 0)));
        if (meta.contains(QStringLiteral("airfoil")))
            row(tr("Section"), QStringLiteral("%1 <span class='dim'>(%2)</span>").arg(meta.value(QStringLiteral("airfoil")).toString(), meta.value(QStringLiteral("section")).toString()));
        if (meta.contains(QStringLiteral("mac_m"))) row(tr("Planform"), tr("%1 m², MAC %2 mm").arg(num(meta.value(QStringLiteral("area_m2")).toDouble(), 3), num(meta.value(QStringLiteral("mac_m")).toDouble() * 1000, 0)));
        for (const QJsonValue &cv : meta.value(QStringLiteral("controls")).toArray()) {
            const QJsonObject k = cv.toObject();
            const QJsonArray span = k.value(QStringLiteral("span")).toArray();
            row(k.value(QStringLiteral("name")).toString(), tr("%1–%2 % span, hinge %3 % chord")
                                                                  .arg(num(span[0].toDouble() * 100, 0), num(span[1].toDouble() * 100, 0), num(k.value(QStringLiteral("hinge")).toDouble() * 100, 0)));
        }
        h += QStringLiteral("</table>");
        const QString note = p.value(QStringLiteral("note")).toString();
        if (!note.isEmpty()) h += QStringLiteral("<p class='warn'>%1</p>").arg(esc(note));
        props_->setHtml(h);
        return;
    }
}

void CadStudio::showAnalysis() {
    const QJsonObject a = mesh_.value(QStringLiteral("analysis")).toObject();
    const QJsonObject st = mesh_.value(QStringLiteral("stats")).toObject();
    QString h = QStringLiteral("<table>");
    auto row = [&](const QString &k, const QString &v, const QString &cls = QString()) {
        h += QStringLiteral("<tr><th>%1</th><td class='%3'>%2</td></tr>").arg(k, v, cls);
    };
    row(tr("Mass"), num(mesh_.value(QStringLiteral("mass_kg")).toDouble(), 3) + tr(" kg"));
    if (a.contains(QStringLiteral("error"))) {
        h += QStringLiteral("</table><p class='bad'>%1</p>").arg(esc(a.value(QStringLiteral("error")).toString()));
        numbers_->setHtml(h);
        return;
    }
    const double sm = a.value(QStringLiteral("static_margin")).toDouble();
    row(tr("Static margin"), num(sm * 100, 1) + QStringLiteral(" %"), sm < 0.03 ? QStringLiteral("bad") : sm > 0.25 ? QStringLiteral("warn") : QStringLiteral("ok"));
    row(tr("Neutral point"), num(a.value(QStringLiteral("x_np")).toDouble() * 1000, 0) + tr(" mm"));
    if (a.contains(QStringLiteral("cn_beta"))) {
        const double cnb = a.value(QStringLiteral("cn_beta")).toDouble();
        row(tr("Weathercock Cn_β"), num(cnb, 3) + tr(" /rad"), cnb <= 0 ? QStringLiteral("bad") : QString());
    }
    const QJsonObject vol = a.value(QStringLiteral("volumes")).toObject();
    if (!vol.isEmpty()) {
        QString t = tr("H %1 · V %2").arg(num(vol.value(QStringLiteral("v_h")).toDouble(), 2), num(vol.value(QStringLiteral("v_v")).toDouble(), 3));
        if (vol.value(QStringLiteral("v_c")).toDouble() > 0) t += tr(" · canard %1").arg(num(vol.value(QStringLiteral("v_c")).toDouble(), 2));
        row(tr("Tail volumes"), t);
    }
    row(tr("Stall"), num(a.value(QStringLiteral("v_stall")).toDouble(), 1) + tr(" m/s"));
    row(tr("Trim speed"), a.value(QStringLiteral("trim_v")).isDouble() ? num(a.value(QStringLiteral("trim_v")).toDouble(), 1) + tr(" m/s") : tr("does not trim"),
        a.value(QStringLiteral("trim_v")).isDouble() ? QString() : QStringLiteral("bad"));
    if (a.value(QStringLiteral("elevator_loiter_deg")).isDouble()) {
        const double de = a.value(QStringLiteral("elevator_loiter_deg")).toDouble();
        row(tr("Loiter elevator"), num(de, 1) + QStringLiteral("°"), std::abs(de) > 10 ? QStringLiteral("warn") : QString());
    }
    row(tr("Best L/D"), num(a.value(QStringLiteral("ld_max")).toDouble(), 1));
    // the wing's spar under the lattice's span loading (design/loads.py)
    const QJsonObject ld = a.value(QStringLiteral("loads")).toObject();
    if (!ld.isEmpty()) {
        const double ms = ld.value(QStringLiteral("margin")).toDouble();
        row(tr("Spar at %1 g").arg(num(ld.value(QStringLiteral("n_limit")).toDouble(), 1)),
            tr("%1, to %2 g").arg((ms >= 0 ? QStringLiteral("+") : QString()) + num(100 * ms, 0) + QStringLiteral(" %"),
                                         num(ld.value(QStringLiteral("n_allowable")).toDouble(), 1)),
            ms < 0 ? QStringLiteral("bad") : (ms < 0.25 ? QStringLiteral("warn") : QString()));
        const double tip = ld.value(QStringLiteral("tip_deflection_limit_m")).toDouble();
        const double semi = ld.value(QStringLiteral("semi_span_m")).toDouble();
        // static aeroelasticity (design/aeroelastic.py): the lower of divergence and aileron reversal
        if (ld.contains(QStringLiteral("v_clear"))) {
            auto speed = [&](const char *k) {
                const QJsonValue v = ld.value(QLatin1String(k));
                return v.isDouble() ? num(v.toDouble(), 0) + tr(" m/s") : tr("none");
            };
            const QString bad = ld.value(QStringLiteral("aeroelastic_ok")).toBool() ? QString() : QStringLiteral("bad");
            row(tr("Reversal · divergence"), tr("%1 · %2").arg(speed("v_reversal"), speed("v_divergence")), bad);
            // flutter (design/flutter.py): bending-torsion, Theodorsen strips, root clamped
            row(tr("Flutter"),
                ld.value(QStringLiteral("flutter_hz")).isDouble()
                    ? tr("%1 at %2 Hz").arg(speed("v_flutter"), num(ld.value(QStringLiteral("flutter_hz")).toDouble(), 0))
                    : speed("v_flutter"),
                bad);
            if (ld.value(QStringLiteral("aileron_effectiveness")).isDouble()) {
                const double eff = ld.value(QStringLiteral("aileron_effectiveness")).toDouble();
                row(tr("Ailerons at V_C"), num(100 * eff, 0) + QStringLiteral(" %"), eff < 0.7 ? QStringLiteral("warn") : QString());
            }
        }
        // and its elastic twist there, streamwise (a swept wing's bending included), in the pull-up
        const double twist = ld.value(QStringLiteral("tip_twist_limit_deg")).toDouble();
        row(tr("Tip deflection"),
            tr("%1 mm (%2 %) · %3°").arg(num(tip * 1000, 0), num(semi > 0 ? 100 * tip / semi : 0, 1),
                                        (twist >= 0 ? QStringLiteral("+") : QString()) + num(twist, 2)),
            (semi > 0 && tip / semi > 0.1) || std::abs(twist) > 2.0 ? QStringLiteral("warn") : QString());
    }
    row(tr("Endurance"), num(a.value(QStringLiteral("endurance_min")).toDouble(), 0) + tr(" min"));
    row(tr("Range"), num(a.value(QStringLiteral("range_km")).toDouble(), 1) + tr(" km"));
    // the mission's requirements, met or missed (design/requirements.py)
    const QJsonArray req = a.value(QStringLiteral("mission")).toArray();
    if (!req.isEmpty()) {
        int met = 0;
        for (const QJsonValue &v : req) met += v.toObject().value(QStringLiteral("ok")).toBool() ? 1 : 0;
        row(tr("Mission"), tr("%1 of %2 met").arg(met).arg(req.size()), met == req.size() ? QStringLiteral("ok") : QStringLiteral("bad"));
        for (const QJsonValue &v : req) {
            const QJsonObject r = v.toObject();
            const QString unit = QLatin1Char(' ') + r.value(QStringLiteral("unit")).toString();
            const QString have = r.value(QStringLiteral("have")).isDouble() ? num(r.value(QStringLiteral("have")).toDouble(), 2) : tr("n/a");
            row(QStringLiteral("  ") + r.value(QStringLiteral("name")).toString(),
                tr("%1 (need %2)").arg(have + unit, num(r.value(QStringLiteral("need")).toDouble(), 2) + unit),
                r.value(QStringLiteral("ok")).toBool() ? QString() : QStringLiteral("bad"));
        }
    }
    h += QStringLiteral("<tr><td colspan=2 class='dim' style='padding-top:10px'>Geometry</td></tr>");
    row(tr("Wetted area"), num(st.value(QStringLiteral("wetted_area_m2")).toDouble(), 3) + tr(" m²"));
    row(tr("Enclosed volume"), num(st.value(QStringLiteral("enclosed_volume_m3")).toDouble() * 1000, 2) + tr(" L"));
    QString gearNotes;
    const QJsonObject g = a.value(QStringLiteral("gear")).toObject();
    if (!g.isEmpty()) {
        const bool tri = g.value(QStringLiteral("kind")).toString() == QStringLiteral("tricycle");
        auto d = [&](const char *k) { return g.value(QLatin1String(k)).toDouble(); };
        h += QStringLiteral("<tr><td colspan=2 class='dim' style='padding-top:10px'>%1</td></tr>").arg(tri ? tr("Landing gear · tricycle") : tr("Landing gear · tail-dragger"));
        row(tri ? tr("Nose wheel load") : tr("Tail wheel load"), num(d("single_share") * 100, 0) + QStringLiteral(" %"));
        row(tri ? tr("Tip-back angle") : tr("CG behind mains"), num(d("cg_angle_deg"), 0) + QStringLiteral("°"));
        row(tr("Overturn angle"), num(d("overturn_deg"), 0) + QStringLiteral("°"), d("overturn_deg") > 63 ? QStringLiteral("bad") : QString());
        row(tr("Prop clearance"), num(d("prop_clear_m") * 1000, 0) + tr(" mm"), d("prop_clear_m") <= 0 ? QStringLiteral("bad") : QString());
        if (tri) row(tr("Tail strikes at"), num(d("tail_strike_deg"), 0) + QStringLiteral("°"));
        else row(tr("Prop, tail up"), num(d("prop_clear_tail_up_m") * 1000, 0) + tr(" mm"), d("prop_clear_tail_up_m") <= 0 ? QStringLiteral("bad") : QString());
        row(tr("Wheel drag area"), num(a.value(QStringLiteral("gear_cda_m2")).toDouble() * 1e4, 0) + tr(" cm²"));
        for (const QJsonValue &fv : g.value(QStringLiteral("findings")).toArray()) {
            const QJsonArray f = fv.toArray();
            gearNotes += QStringLiteral("<p class='%1'>%2</p>").arg(f.at(0).toString() == QStringLiteral("error") ? QStringLiteral("bad") : QStringLiteral("warn"),
                                                                 esc(tr("Landing gear: %1").arg(f.at(1).toString())));
        }
    }
    const QJsonObject hz = mesh_.value(QStringLiteral("harness")).toObject();
    QString wiringNotes;
    if (!hz.isEmpty()) {
        h += QStringLiteral("<tr><td colspan=2 class='dim' style='padding-top:10px'>Wiring</td></tr>");
        if (hz.contains(QStringLiteral("error"))) {
            row(tr("Harness"), tr("not generated"), QStringLiteral("warn"));
            wiringNotes += QStringLiteral("<p class='warn'>%1</p>").arg(esc(hz.value(QStringLiteral("error")).toString()));
        } else {
            row(tr("Harness"), tr("%1 runs · %2 g").arg(hz.value(QStringLiteral("runs")).toInt()).arg(num(hz.value(QStringLiteral("harness_g")).toDouble(), 0)));
            int errors = 0, warnings = 0;
            for (const QJsonValue &fv : hz.value(QStringLiteral("findings")).toArray()) {
                const QJsonObject f = fv.toObject();
                const QString lvl = f.value(QStringLiteral("level")).toString();
                if (lvl == QStringLiteral("info")) continue;
                (lvl == QStringLiteral("error") ? errors : warnings)++;
                wiringNotes += QStringLiteral("<p class='%1'>%2</p>").arg(lvl == QStringLiteral("error") ? QStringLiteral("bad") : QStringLiteral("warn"),
                                                                        esc(f.value(QStringLiteral("text")).toString()));
            }
            row(tr("Electrical checks"), errors ? tr("%1 failing").arg(errors) : warnings ? tr("%1 to look at").arg(warnings) : tr("all pass"),
                errors ? QStringLiteral("bad") : warnings ? QStringLiteral("warn") : QStringLiteral("ok"));
        }
    }
    h += QStringLiteral("</table>");
    h += gearNotes + wiringNotes;
    if (!configNotes_.isEmpty()) h += QStringLiteral("<p class='dim'>%1</p>").arg(esc(configNotes_));
    for (const QJsonValue &w : a.value(QStringLiteral("warnings")).toArray()) h += QStringLiteral("<p class='warn'>%1</p>").arg(esc(w.toString()));
    for (const QJsonValue &w : mesh_.value(QStringLiteral("fit")).toArray()) h += QStringLiteral("<p class='warn'>■ %1</p>").arg(esc(w.toString()));
    for (const QJsonValue &fv : mesh_.value(QStringLiteral("findings")).toArray())
        h += QStringLiteral("<p class='bad'>%1</p>").arg(esc(fv.toObject().value(QStringLiteral("text")).toString()));
    numbers_->setHtml(h);
}

void CadStudio::setDirty(bool on) {
    dirty_ = on;
    reset_->setEnabled(on);
    save_->setEnabled(on || !label_.isEmpty());
}

void CadStudio::save() {
    QString code = code_;
    if (code.isEmpty()) {
        bool ok = false;
        code = QInputDialog::getText(this, tr("Save model"), tr("Code name (2-8 capitals or digits):"), QLineEdit::Normal, QString(), &ok).trimmed().toUpper();
        if (!ok) return;
        if (!QRegularExpression(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$")).match(code).hasMatch()) {
            QMessageBox::warning(this, tr("Save model"), tr("Use 2-8 capitals or digits, starting with a letter."));
            return;
        }
    }
    const QString dir = fleetDir_ + QStringLiteral("/models/") + code;
    QDir().mkpath(dir);
    int next = 1;
    for (const QString &n : QDir(dir).entryList({QStringLiteral("rev-*.toml")}, QDir::Files)) next = std::max(next, n.mid(4, 3).toInt() + 1);
    QString text = patched();
    auto setModel = [&](const QString &k, const QString &v) { text = setField(text, QStringLiteral("[model]"), 0, k, v); };
    setModel(QStringLiteral("codename"), QLatin1Char('"') + code + QLatin1Char('"'));
    setModel(QStringLiteral("revision"), QString::number(next));
    setModel(QStringLiteral("date"), QLatin1Char('"') + QDate::currentDate().toString(Qt::ISODate) + QLatin1Char('"'));
    const QString from = code_.isEmpty() ? label_ : QStringLiteral("rev %1").arg(revision_);
    setModel(QStringLiteral("notes"), QStringLiteral("\"Edited in 3D · CAD from %1.\"").arg(from));
    const QString path = dir + QStringLiteral("/rev-%1.toml").arg(next, 3, 10, QLatin1Char('0'));
    QFile f(path);
    if (f.exists() || !f.open(QIODevice::WriteOnly | QIODevice::NewOnly)) {
        QMessageBox::warning(this, tr("Save model"), tr("Could not write %1").arg(path));
        return;
    }
    f.write(text.toUtf8());
    f.close();
    status_->setText(tr("Saved %1 rev %2").arg(code).arg(next));
    emit savedRevision(code, next);
    code_ = code;
    open(code, next);
}

void CadStudio::exportAs(const QString &kind) {
    if (original_.isEmpty()) return;
    const QString name = (code_.isEmpty() ? QStringLiteral("model") : code_.toLower()) + QLatin1Char('.') + kind;
    const QString path = QFileDialog::getSaveFileName(this, tr("Export %1").arg(kind.toUpper()), QDir::home().filePath(name));
    if (path.isEmpty()) return;
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("mesh"), QStringLiteral("--stdin"), QStringLiteral("--") + kind, path},
                  patched().toUtf8(), [this, path](const QJsonDocument &, const QString &err) {
                      status_->setText(err.isEmpty() ? tr("Exported %1").arg(path) : tr("Export failed: %1").arg(err));
                  });
}
