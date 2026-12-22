#include "StereoCheck.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString val(const J &x) {
    return x.is_null() ? "—" : QString::number(x.get<double>(), 'f', 3);
}
QString label(const J &x) {
    return QString::fromStdString(x.get<string>());
}
struct Checked {
    RigCheck value;
    QString error;
};
} // namespace
StereoCheck::StereoCheck(QWidget *parent, fs::path folder, const J &input, const J &solution)
    : QDialog(parent), root(std::move(folder)), snapshot(input), bundle(solution) {
    setWindowTitle("留出复核   /   双目校正与独立预测");
    resize(1280, 740);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(18, 16, 18, 16);
    layout->setSpacing(12);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("双目复核");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    first = new QComboBox;
    second = new QComboBox;
    for (auto &sensor : snapshot.at("manifest").at("sensors")) {
        first->addItem(label(sensor));
        second->addItem(label(sensor));
    }
    second->setCurrentIndex(1);
    bar->addWidget(new QLabel("左"));
    bar->addWidget(first);
    bar->addWidget(new QLabel("右"));
    bar->addWidget(second);
    measure = new QDoubleSpinBox;
    measure->setRange(0, 1000000);
    measure->setSpecialValueText("基线未实测");
    measure->setDecimals(3);
    measure->setSuffix(" mm");
    measure->setVisible(bundle.at("mode") != "dataset_review");
    bar->addWidget(measure);
    run = new QPushButton("运行复核");
    run->setObjectName("validateStereo");
    bar->addWidget(run);
    save = new QPushButton("导出校正图与报告…");
    bar->addWidget(save);
    stats = new QLabel;
    stats->setTextFormat(Qt::PlainText);
    stats->setWordWrap(true);
    stats->setStyleSheet("background:#173442;color:#a0f2df;padding:10px;border-radius:4px");
    layout->addWidget(stats);
    details = new QLabel;
    details->setWordWrap(true);
    details->setTextFormat(Qt::PlainText);
    layout->addWidget(details);
    canvas = new Canvas;
    layout->addWidget(canvas, 1);
    auto bottom = new QHBoxLayout;
    layout->addLayout(bottom);
    bottom->addWidget(new QLabel("留出帧"));
    frames = new QComboBox;
    frames->setObjectName("rectifiedFrame");
    bottom->addWidget(frames);
    bottom->addStretch();
    guides = new QCheckBox("水平参考线");
    guides->setChecked(true);
    bottom->addWidget(guides);
    auto fit = new QPushButton("适应画面");
    bottom->addWidget(fit);
    connect(fit, &QPushButton::clicked, canvas, &Canvas::fit);
    connect(guides, &QCheckBox::toggled, this, [this] { preview(); });
    connect(frames, &QComboBox::currentIndexChanged, this, [this] { preview(); });
    for (auto box : {first, second})
        connect(box, &QComboBox::currentIndexChanged, this, [this] { clear(); });
    connect(measure, &QDoubleSpinBox::valueChanged, this, [this] { clear(); });
    connect(run, &QPushButton::clicked, this, [this] { start(); });
    connect(this, &QDialog::finished, this, [this] {
        if (job)
            job->cancel = true;
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path =
            QFileDialog::getSaveFileName(this, "输入新的校正报告目录名",
                                         QString::fromStdString((root.parent_path() / "checks").u8string()));
        if (path.isEmpty())
            return;
        try {
            Job j;
            saveChecks(check, snapshot, root, fs::u8path(path.toStdString()), j);
            QMessageBox::information(this, "导出成功", path + "/checks.json");
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "导出失败", QString::fromUtf8(e.what()));
        }
    });
    clear();
}
void StereoCheck::clear() {
    check = RigCheck{};
    frames->clear();
    canvas->base = {};
    canvas->viewport()->update();
    save->setEnabled(false);
    stats->setText(first->currentIndex() == second->currentIndex()
                       ? "请选择两台不同的相机"
                       : "选定相机对后，运行双向留出预测与公共视域检查。");
    run->setEnabled(first->currentIndex() != second->currentIndex());
    details->setText(bundle.at("mode") == "dataset_review" ? "图集复现，时间同步与实际尺度未核验。"
                                                           : "实测基线仅用于差值比较。");
}
void StereoCheck::start() {
    if (job) {
        job->cancel = true;
        stats->setText("正在取消…");
        return;
    }
    clear();
    job = std::make_shared<Job>();
    first->setEnabled(false);
    second->setEnabled(false);
    measure->setEnabled(false);
    run->setText("取消");
    stats->setText("正在计算重映射与留出预测…");
    auto watcher = new QFutureWatcher<Checked>(this);
    connect(watcher, &QFutureWatcher<Checked>::finished, this, [this, watcher] {
        auto completed = watcher->result();
        watcher->deleteLater();
        job.reset();
        first->setEnabled(true);
        second->setEnabled(true);
        measure->setEnabled(true);
        run->setText("运行复核");
        if (!completed.error.isEmpty()) {
            stats->setText(completed.error);
            return;
        }
        check = std::move(completed.value);
        showCheck();
    });
    watcher->setFuture(
        QtConcurrent::run([input = snapshot, output = bundle, a = first->currentText().toStdString(),
                           b = second->currentText().toStdString(), mm = measure->value(), token = job] {
            try {
                return Checked{checkRig(input, output, a, b, mm, *token), {}};
            } catch (const Cancelled &) {
                return Checked{{}, "已取消"};
            } catch (const std::exception &e) {
                return Checked{{}, QString::fromUtf8(e.what())};
            }
        }));
}
void StereoCheck::showCheck() {
    auto &doc = check.report;
    QStringList fields;
    fields << QString("基线 %1 mm").arg(val(doc.at("baseline_mm")));
    if (!doc.at("baseline_delta_mm").is_null())
        fields << "估计减实测 " + val(doc.at("baseline_delta_mm")) + " mm";
    for (auto &d : doc.at("directions"))
        fields << QString("%1 → %2  P95 %3 px (%4 点)")
                      .arg(label(d.at("from")), label(d.at("to")), val(d.at("p95_px")))
                      .arg(d.at("points").get<int>());
    fields << "纵向视差 P95 " + val(doc.at("vertical").at("p95_px")) + " px";
    stats->setText(fields.join("     ·     "));
    QString sub = doc.at("mode") == "dataset_review" ? "图集复现，时间同步与尺度未核验    /    " : "";
    sub += QString("共视留出 %1 组    ·    缺失 %2 组    ·    基本环 %3 个    ·    ")
               .arg(doc.at("groups").size())
               .arg(doc.at("missing").size())
               .arg(doc.at("cycles").size());
    save->setEnabled(true);
    if (!check.rect.ready()) {
        details->setText(sub + "无法校正    " + label(check.rect.spec.at("reason")));
        return;
    }
    details->setText(sub + QString("公共视域占虚拟图像 %1%    ·    虚拟焦距 %2 px")
                               .arg(100 * check.rect.spec.at("common_fraction").get<double>(), 0, 'f', 1)
                               .arg(val(check.rect.spec.at("focal_px"))));
    QSignalBlocker block(frames);
    for (auto &group : doc.at("groups"))
        frames->addItem(label(group.at("frames")[0]) + "   /   " + label(group.at("frames")[1]) +
                        "     ·     纵向 P95 " + val(group.at("vertical").at("p95_px")) + " px");
    preview();
}
void StereoCheck::preview() {
    canvas->base = {};
    canvas->viewport()->update();
    if (frames->currentIndex() < 0)
        return;
    try {
        int i = frames->currentIndex();
        cv::Mat image;
        cv::hconcat(check.render(snapshot, root, i, 0), check.render(snapshot, root, i, 1), image);
        canvas->base = QPixmap::fromImage(
            QImage(image.data, image.cols, image.rows, int(image.step), QImage::Format_BGR888));
        QPainter p(&canvas->base);
        if (guides->isChecked()) {
            p.setPen(QPen(QColor(54, 246, 205, 190), 2));
            for (int y = 20; y < image.rows; y += 40)
                p.drawLine(0, y, image.cols, y);
        }
        p.setPen(QPen(QColor("#0a1820"), 5));
        p.drawLine(image.cols / 2, 0, image.cols / 2, image.rows);
        p.end();
        canvas->sc.setSceneRect(canvas->base.rect());
        canvas->fit();
    } catch (const std::exception &e) {
        details->setText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
