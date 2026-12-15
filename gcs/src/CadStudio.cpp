#include "CadStudio.h"

#include "Plate.h"
#include "Py.h"
#include "Theme.h"
#include "Viewer3D.h"

#include <QButtonGroup>
#include <QComboBox>
#include <QDate>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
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
    if (g == QStringLiteral("surfaces")) return QObject::tr("SURFACES");
    if (g == QStringLiteral("body")) return QObject::tr("BODY");
    if (g == QStringLiteral("propulsion")) return QObject::tr("PROPULSION");
    return QObject::tr("INTERNALS");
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
    auto *scroll = new QScrollArea;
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
    reset_ = button(tr("RESET"), "secondary");
    save_ = button(tr("SAVE REVISION"));
    save_->setToolTip(tr("Write the edits as the next revision; existing revisions are never changed"));
    reset_->setEnabled(false);
    save_->setEnabled(false);
    btns->addWidget(reset_);
    btns->addWidget(save_, 1);
    left->body()->addLayout(btns);
    split->addWidget(left);

    // ---------------------------------------------------------------- centre: viewport + tools
    auto *centre = new Plate(tr("3D model"));
    auto *tools = new QHBoxLayout;
    tools->setSpacing(4);
    const struct { const char *t; Viewer3D::View v; } views[] = {
        {"ISO", Viewer3D::View::Iso}, {"TOP", Viewer3D::View::Top}, {"FRONT", Viewer3D::View::Front}, {"SIDE", Viewer3D::View::Side}, {"FIT", Viewer3D::View::Fit}};
    view_ = new Viewer3D;
    for (const auto &v : views) {
        auto *b = button(tr(v.t), "secondary");
        const Viewer3D::View which = v.v;
        connect(b, &QPushButton::clicked, this, [this, which] { view_->setView(which); });
        tools->addWidget(b);
    }
    tools->addSpacing(12);
    auto *modes = new QButtonGroup(this);
    const char *modeNames[] = {"SHADED", "EDGES", "X-RAY"};
    for (int i = 0; i < 3; ++i) {
        modeBtn_[i] = button(tr(modeNames[i]), "secondary", true);
        modes->addButton(modeBtn_[i], i);
        tools->addWidget(modeBtn_[i]);
    }
    modeBtn_[0]->setChecked(true);
    connect(modes, &QButtonGroup::idClicked, this, [this](int id) { view_->setMode(Viewer3D::Mode(id)); });
    tools->addSpacing(12);
    sectionBtn_ = button(tr("SECTION"), "secondary", true);
    sectionAxis_ = new QComboBox;
    sectionAxis_->addItems({tr("X"), tr("Y"), tr("Z")});
    sectionAxis_->setToolTip(tr("Cut across x (fuselage stations), y (buttock lines) or z (waterlines)"));
    sectionPos_ = new QSlider(Qt::Horizontal);
    sectionPos_->setRange(0, 1000);
    sectionPos_->setValue(500);
    sectionPos_->setMinimumWidth(70);
    sectionAxis_->setMinimumContentsLength(4);
    sectionAxis_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    sectionAxis_->setEnabled(false);
    sectionPos_->setEnabled(false);
    auto applySection = [this] {
        const bool on = sectionBtn_->isChecked();
        sectionAxis_->setEnabled(on);
        sectionPos_->setEnabled(on);
        view_->setSection(on, sectionAxis_->currentIndex(), sectionPos_->value() / 1000.0);
    };
    connect(sectionBtn_, &QPushButton::toggled, this, applySection);
    connect(sectionAxis_, &QComboBox::currentIndexChanged, this, applySection);
    connect(sectionPos_, &QSlider::valueChanged, this, applySection);
    tools->addWidget(sectionBtn_);
    tools->addWidget(sectionAxis_);
    tools->addWidget(sectionPos_, 1);
    markersBtn_ = button(tr("CG · NP"), "secondary", true);
    markersBtn_->setChecked(true);
    connect(markersBtn_, &QPushButton::toggled, view_, &Viewer3D::setMarkersVisible);
    tools->addWidget(markersBtn_);
    auto *exp = button(tr("EXPORT"), "secondary");
    auto *menu = new QMenu(exp);
    menu->addAction(tr("STL (millimetres, for slicing)"), this, [this] { exportAs(QStringLiteral("stl")); });
    menu->addAction(tr("OBJ"), this, [this] { exportAs(QStringLiteral("obj")); });
    menu->addAction(tr("glTF 2.0"), this, [this] { exportAs(QStringLiteral("gltf")); });
    exp->setMenu(menu);
    tools->addWidget(exp);
    for (QPushButton *b : centre->findChildren<QPushButton *>()) b->setStyleSheet(QStringLiteral("padding: 4px 9px; min-width: 0;"));
    centre->body()->addLayout(tools);
    centre->body()->addWidget(view_, 1);
    auto *defRow = new QHBoxLayout;
    auto *defName = new QLabel(tr("CONTROL DEFLECTION"));
    defName->setObjectName(QStringLiteral("dim"));
    deflect_ = new QSlider(Qt::Horizontal);
    deflect_->setRange(-25, 25);
    deflect_->setValue(0);
    deflect_->setToolTip(tr("Swing the control surfaces about their hinges: ailerons and elevons as for a roll, elevators, flaps and rudders together"));
    deflectLabel_ = new QLabel(QStringLiteral("0°"));
    deflectLabel_->setMinimumWidth(40);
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
    defRow->addWidget(defName);
    defRow->addWidget(deflect_, 1);
    defRow->addWidget(deflectLabel_);
    centre->body()->addLayout(defRow);
    auto *hint = new QLabel(tr("Drag to orbit · right-drag or shift-drag to pan · wheel to zoom at the cursor · click a part to select · double-click to focus"));
    hint->setObjectName(QStringLiteral("dim"));
    centre->body()->addWidget(hint);
    split->addWidget(centre);

    // ---------------------------------------------------------------- right: parts + numbers
    auto *right = new QSplitter(Qt::Vertical);
    auto *partsPlate = new Plate(tr("Parts"));
    parts_ = new QTreeWidget;
    parts_->setHeaderHidden(true);
    parts_->setRootIsDecorated(true);
    parts_->setMinimumWidth(240);
    partsPlate->body()->addWidget(parts_);
    props_ = infoBox();
    props_->setMaximumHeight(190);
    partsPlate->body()->addWidget(props_);
    right->addWidget(partsPlate);
    auto *numPlate = new Plate(tr("Analysis"));
    numbers_ = infoBox();
    numPlate->body()->addWidget(numbers_);
    right->addWidget(numPlate);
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
    code_ = code;
    revision_ = revision;
    label_.clear();
    loading_ = true;
    if (model_->currentText() != code) model_->setCurrentText(code);
    loading_ = false;
    status_->setText(tr("Loading %1…").arg(code));
    mesh_ = QJsonObject();
    loadModel();
}

void CadStudio::openText(const QString &toml, const QString &label) {
    code_.clear();
    revision_ = 0;
    label_ = label;
    original_ = toml;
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
        original_ = QString::fromUtf8(f.readAll());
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

    auto section = [&](const QString &title) {
        auto *l = new QLabel(title.toUpper());
        l->setFont(ui(9.5, 600));
        l->setStyleSheet(QStringLiteral("color: %1; padding-top: 10px;").arg(kDim.name()));
        col->addWidget(l);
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
    for (int i = 0; i < surfaces.size(); ++i) {
        const QJsonObject s = surfaces[i].toObject();
        const bool vertical = s.value(QStringLiteral("vertical")).toBool();
        const QString role = s.value(QStringLiteral("role")).toString();
        auto *form = section(s.value(QStringLiteral("name")).toString());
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
    const QJsonObject bat = model.value(QStringLiteral("battery")).toObject();
    if (!bat.isEmpty()) {
        auto *form = section(tr("Battery (moves the CG)"));
        spin(form, tr("Station x"), QStringLiteral("[battery]"), 0, QStringLiteral("x"), bat.value(QStringLiteral("x")).toDouble(), -2, 5, 0.005, 3, tr(" m"));
    }
    if (surfaces.isEmpty()) {
        auto *l = new QLabel(tr("No editable fields: save it from SYNTHESIZE first to edit it here."));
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
            value = QString::number(e.spin->value(), 'g', 8);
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
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("mesh"), QStringLiteral("--stdin"), QStringLiteral("--analyse")},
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

void CadStudio::showMesh(const QJsonObject &mesh, bool keepCamera) {
    mesh_ = mesh;
    view_->setMesh(mesh, keepCamera);
    fillParts();
    showAnalysis();
    const QJsonObject st = mesh.value(QStringLiteral("stats")).toObject();
    QString what = label_.isEmpty() ? QStringLiteral("%1 rev %2").arg(code_).arg(revision_) : label_;
    status_->setText(tr("%1%2 · %3 parts · %4 triangles · %5")
                         .arg(what, dirty_ ? tr(" (edited)") : QString())
                         .arg(st.value(QStringLiteral("parts")).toInt())
                         .arg(st.value(QStringLiteral("triangles")).toInt())
                         .arg(st.value(QStringLiteral("closed")).toBool() ? tr("all solids closed") : tr("open surfaces")));
    if (!view_->selected().isEmpty()) showPart(view_->selected());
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
    row(tr("Stall"), num(a.value(QStringLiteral("v_stall")).toDouble(), 1) + tr(" m/s"));
    row(tr("Trim speed"), a.value(QStringLiteral("trim_v")).isDouble() ? num(a.value(QStringLiteral("trim_v")).toDouble(), 1) + tr(" m/s") : tr("does not trim"),
        a.value(QStringLiteral("trim_v")).isDouble() ? QString() : QStringLiteral("bad"));
    row(tr("Best L/D"), num(a.value(QStringLiteral("ld_max")).toDouble(), 1));
    row(tr("Endurance"), num(a.value(QStringLiteral("endurance_min")).toDouble(), 0) + tr(" min"));
    row(tr("Range"), num(a.value(QStringLiteral("range_km")).toDouble(), 1) + tr(" km"));
    h += QStringLiteral("<tr><td colspan=2 class='dim' style='padding-top:10px'>GEOMETRY</td></tr>");
    row(tr("Wetted area"), num(st.value(QStringLiteral("wetted_area_m2")).toDouble(), 3) + tr(" m²"));
    row(tr("Enclosed volume"), num(st.value(QStringLiteral("enclosed_volume_m3")).toDouble() * 1000, 2) + tr(" L"));
    h += QStringLiteral("</table>");
    for (const QJsonValue &w : a.value(QStringLiteral("warnings")).toArray()) h += QStringLiteral("<p class='warn'>%1</p>").arg(esc(w.toString()));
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
