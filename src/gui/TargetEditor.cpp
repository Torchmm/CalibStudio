#include "TargetEditor.hpp"
#include "core/CalibrationService.hpp"
#include <QtConcurrent/QtConcurrentRun>
namespace studio {
using namespace mono;
namespace {
QString label(const std::string &v) {
    return QString::fromStdString(v);
}
QImage raster(const cv::Mat &m) {
    return QImage(m.data, m.cols, m.rows, m.step,
                  m.channels() == 1 ? QImage::Format_Grayscale8 : QImage::Format_BGR888)
        .copy();
}
void require(bool ok, const char *reason) {
    if (!ok)
        throw std::runtime_error(reason);
}
void writeNew(const QString &path, const QByteArray &bytes) {
    QFile file(path);
    require(file.open(QIODevice::NewOnly | QIODevice::WriteOnly), "请选择尚不存在的文件");
    require(file.write(bytes) == bytes.size() && file.flush(), "文件未完整写入");
}
} // namespace
TargetEditor::TargetEditor(QWidget *parent, const QString &photo) : QDialog(parent), current(photo) {
    setWindowTitle("靶标编辑器   /   图案与观测检查");
    resize(1100, 800);
    auto root = new QVBoxLayout(this);
    auto bar = new QHBoxLayout;
    root->addLayout(bar);
    auto action = [&](QString text, auto fn) {
        auto b = new QPushButton(text);
        bar->addWidget(b);
        connect(b, &QPushButton::clicked, this, [this, fn] {
            try {
                fn();
            } catch (const std::exception &e) {
                status->setText(QString::fromUtf8(e.what()));
            }
        });
        return b;
    };
    action("打开模板…", [this] {
        auto file = QFileDialog::getOpenFileName(this, "打开靶标", {}, "模板 (*.json)");
        if (!file.isEmpty())
            load(Target::parse(J::parse(bytes(fs::u8path(file.toStdString())))));
    });
    action("保存模板…", [this] {
        auto t = specification();
        auto file = QFileDialog::getSaveFileName(this, "另存靶标", "target.json");
        if (!file.isEmpty()) {
            writeNew(file, QByteArray::fromStdString(t.config().dump(2)));
            status->setText("已保存    /    " + file);
        }
    });
    action("实际尺寸 PDF…", [this] {
        auto file = QFileDialog::getSaveFileName(this, "导出打印文件", "target.pdf");
        if (!file.isEmpty()) {
            writePDF(specification(), file);
            status->setText("已导出。打印选择实际大小，关闭适应页面，核对比例尺后录入实测值。");
        }
    });
    bar->addStretch();
    action("查看图案", [this] { render(); });
    action("选择检测照片…", [this] {
        auto file =
            QFileDialog::getOpenFileName(this, "选择靶标照片", {}, "图像 (*.jpg *.jpeg *.png *.bmp *.webp)");
        if (!file.isEmpty()) {
            current = file;
            detectPhoto();
        }
    });
    action("检测当前图像", [this] { detectPhoto(); })->setObjectName("primary");
    auto body = new QHBoxLayout;
    root->addLayout(body, 1);
    auto panel = new QWidget;
    panel->setFixedWidth(318);
    body->addWidget(panel);
    auto form = new QFormLayout(panel);
    form->setVerticalSpacing(7);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->addRow("板 ID", id = new QLineEdit("board-01"));
    form->addRow("图案", kind = new QComboBox);
    kind->setObjectName("patternType");
    kind->addItem("棋盘格", "checkerboard");
    kind->addItem("AprilGrid", "aprilgrid");
    kind->addItem("ChArUco", "charuco");
    kind->addItem("对称圆点", "circles");
    kind->addItem("非对称圆点", "asymmetric_circles");
    auto count = [&](QString name, int n) {
        auto b = new QSpinBox;
        b->setRange(2, 100);
        b->setValue(n);
        form->addRow(name, b);
        return b;
    };
    cols = count("列数", 9);
    rows = count("行数", 6);
    auto mm = [&](QString name, double value) {
        auto b = new QDoubleSpinBox;
        b->setRange(0, 2000);
        b->setDecimals(4);
        b->setSuffix(" mm");
        b->setValue(value);
        form->addRow(name, b);
        return b;
    };
    feature = mm("标称特征长度", 30);
    marker = mm("码边长 / 圆直径", 18);
    gap = mm("标签净间隙", 9);
    border = mm("白边", 15);
    form->addRow("标签字典", dictionary = new QComboBox);
    first = count("起始 ID", 2);
    first->setRange(0, 4096);
    first->setValue(0);
    thickness = mm("板厚", 0);
    offset = mm("图案面偏置", 0);
    offset->setMinimum(-2000);
    measured = mm("实测特征长度", 0);
    measured->setSpecialValueText("未测量");
    source = new QLineEdit;
    source->setPlaceholderText("量具与测量记录");
    form->addRow("实测来源", source);
    numbers = new QCheckBox("预览时显示编号");
    numbers->setChecked(true);
    form->addRow(numbers);
    hint = new QLabel;
    hint->setWordWrap(true);
    hint->setStyleSheet("color:#9db5ca;padding:5px");
    form->addRow(hint);
    scene = new QGraphicsScene(this);
    view = new QGraphicsView(scene);
    view->setBackgroundBrush(QColor("#0c1623"));
    view->setRenderHint(QPainter::SmoothPixmapTransform);
    view->setDragMode(QGraphicsView::ScrollHandDrag);
    body->addWidget(view, 1);
    status = new QLabel;
    status->setObjectName("boardStatus");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setStyleSheet("color:#75dfca;padding:6px");
    root->addWidget(status);
    auto refresh = [this] {
        if (!loading)
            render();
    };
    for (auto b : {cols, rows, first})
        connect(b, &QSpinBox::valueChanged, this, refresh);
    for (auto b : {feature, marker, gap, border, thickness, offset, measured})
        connect(b, &QDoubleSpinBox::valueChanged, this, refresh);
    for (auto b : {id, source})
        connect(b, &QLineEdit::textChanged, this, refresh);
    connect(dictionary, &QComboBox::currentIndexChanged, this, refresh);
    connect(numbers, &QCheckBox::toggled, this, refresh);
    connect(kind, &QComboBox::currentIndexChanged, this, [this] {
        if (!loading)
            updateType();
    });
    updateType();
    QTimer::singleShot(0, this, [this] { view->fitInView(scene->sceneRect(), Qt::KeepAspectRatio); });
}
void TargetEditor::updateType() {
    bool importing = loading;
    loading = true;
    if (!importing) {
        measured->setValue(0);
        source->clear();
    }
    auto k = kind->currentIndex();
    cols->setMinimum(k == 1 ? 2 : 3);
    rows->setMinimum(k == 1 ? 2 : 3);
    first->setEnabled(k == 1 || k == 2);
    dictionary->setEnabled(first->isEnabled());
    dictionary->clear();
    if (k == 1)
        dictionary->addItems({"36h11", "25h9", "16h5"});
    if (k == 2)
        dictionary->addItems({"4x4_250", "5x5_1000"});
    gap->setEnabled(k == 1);
    marker->setEnabled(k >= 2);
    hint->setText(QStringList{"行列为内角点数，长度为方格边长。", "行列为标签数，长度为标签黑色外框边长。",
                              "行列为方格数，长度为方格边长。", "行列为圆心数，长度为相邻圆心距。",
                              "行列为圆心数，长度为相邻行距，同一行圆心距为其两倍。"}[k] +
                  "\n坐标原点在图案左上，X 向右，Y 向下。实测尺寸仅校正观测坐标。");
    loading = importing;
    if (!loading)
        render();
}
Target TargetEditor::specification() const {
    J j = {{"schema_version", 2},
           {"board_id", id->text().trimmed().toStdString()},
           {"kind", kind->currentData().toString().toStdString()},
           {"cols", cols->value()},
           {"rows", rows->value()},
           {"feature_mm", feature->value()},
           {"border_mm", border->value()},
           {"thickness_mm", thickness->value()},
           {"face_offset_mm", offset->value()}};
    if (measured->value() > 0) {
        j["measured_feature_mm"] = measured->value();
        j["measurement_source"] = source->text().trimmed().toStdString();
    }
    if (kind->currentIndex() == 1 || kind->currentIndex() == 2) {
        j["first_id"] = first->value();
        j["dictionary"] = dictionary->currentText().toStdString();
    }
    if (kind->currentIndex() == 1)
        j["gap_mm"] = gap->value();
    if (kind->currentIndex() >= 2)
        j["marker_mm"] = marker->value();
    return Target::parse(j);
}
void TargetEditor::load(const Target &t) {
    loading = true;
    kind->setCurrentIndex(kind->findData(label(t.kind)));
    updateType();
    loading = true;
    id->setText(label(t.id));
    cols->setValue(t.cols);
    rows->setValue(t.rows);
    first->setValue(t.first);
    dictionary->setCurrentText(label(t.dictionary));
    feature->setValue(t.feature);
    border->setValue(t.border);
    offset->setValue(t.offset);
    thickness->setValue(t.thickness);
    gap->setValue(t.gap ? t.gap : t.feature * .3);
    marker->setValue(t.marker ? t.marker : t.feature * .6);
    measured->setValue(t.measured.value_or(0));
    source->setText(label(t.source));
    loading = false;
    render();
}
void TargetEditor::display(const cv::Mat &img) {
    scene->clear();
    scene->addPixmap(QPixmap::fromImage(raster(img)));
    scene->setSceneRect(0, 0, img.cols, img.rows);
    view->fitInView(scene->sceneRect(), Qt::KeepAspectRatio);
}
void TargetEditor::render() {
    try {
        auto t = specification();
        auto mm = t.extent();
        display(drawTarget(t, numbers->isChecked()));
        status->setText(
            QString("含白边    %1 × %2 mm      /      %3 个观测点      /      %4")
                .arg(mm.width)
                .arg(mm.height)
                .arg(t.count())
                .arg(t.measured ? QString("实测比例 %1 %").arg(100 * t.scale()) : "实测比例待核对"));
    } catch (const std::exception &e) {
        scene->clear();
        status->setText(QString::fromUtf8(e.what()));
    }
}

void TargetEditor::writePDF(const Target &target, const QString &file) {
    auto mm = target.extent();
    auto bitmap = raster(drawTarget(target));
    QByteArray bytes;
    QBuffer device(&bytes);
    device.open(QIODevice::WriteOnly);
    {
        QPdfWriter writer(&device);
        writer.setResolution(508); // 20 printer dots per mm
        writer.setTitle(label(target.id));
        auto page = QPageSize(QSizeF(std::max(70., mm.width + 10), mm.height + 25), QPageSize::Millimeter,
                              "Target", QPageSize::ExactMatch);
        require(writer.setPageSize(page) && writer.setPageMargins(QMarginsF(), QPageLayout::Millimeter),
                "无效的打印纸张");
        QPainter p(&writer);
        require(p.isActive(), "无法启动 PDF 绘制");
        p.setRenderHint(QPainter::LosslessImageRendering);
        p.drawImage(QRectF(100, 100, mm.width * 20, mm.height * 20), bitmap);
        int y = cvRound((mm.height + 14) * 20);
        p.setPen(QPen(Qt::black, 3));
        p.drawLine(100, y, 1100, y);
        for (int i = 0; i <= 50; i++)
            p.drawLine(100 + 20 * i, y, 100 + 20 * i, y - (i % 10 ? 26 : 65));
        QFont font;
        font.setPixelSize(54);
        p.setFont(font);
        p.drawText(100, y + 90, "50 mm    /    Print at 100%");
        require(p.end(), "PDF 写入失败");
    }
    writeNew(file, bytes);
}
void TargetEditor::detectPhoto() {
    require(!current.isEmpty(), "请先选择检测照片，或在单目工作台打开图像。");
    auto target = specification();
    scene->clear();
    status->setText("已请求检测    /    " + QFileInfo(current).fileName());
    auto path = fs::u8path(current.toStdString());
    auto future = QtConcurrent::run([path, target] { return detectTarget(target, image(path)); });
    QProgressDialog progress("正在检测靶标…", "取消", 0, 0, this);
    progress.setMinimumDuration(0);
    progress.setWindowModality(Qt::WindowModal);
    QFutureWatcher<TargetView> watcher;
    connect(&watcher, &QFutureWatcher<TargetView>::finished, &progress, &QProgressDialog::accept);
    watcher.setFuture(future);
    if (!watcher.isFinished())
        progress.exec();
    if (progress.wasCanceled() || !watcher.isFinished()) {
        status->setText("已取消，本次结果不再显示");
        return;
    }
    auto obs = future.result();
    display(obs.image);
    auto &d = obs.data;
    static const QMap<QString, QString> reasons = {
        {"unverified_grid_orientation", "无独立方向依据，禁止用于外参"},
        {"unmeasured_print_scale", "请核实打印比例"},
        {"insufficient_coded_points", "可辨识点不足"},
        {"no_markers", "未检出有效标签"},
        {"incomplete_pattern", "未检出完整图案"},
        {"duplicate_marker", "出现重复标签 ID"},
        {"foreign_marker", "出现不属于本模板的标签"},
        {"inconsistent_geometry", "几何一致性检查未通过"},
        {"mirrored_or_degenerate", "镜像或退化图案"},
        {"too_few_points", "点数不足"},
        {"", "方向与尺度已确认，可进入后续检查"}};
    status->setText(QString("%1    /    %2 个观测点    /    %3")
                        .arg(QFileInfo(current).fileName())
                        .arg(d.at("points").size())
                        .arg(reasons.value(label(d.at("reason").get<string>()), "请检查模板")));
}
} // namespace studio
