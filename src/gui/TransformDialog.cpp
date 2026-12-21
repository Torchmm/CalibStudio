#include "TransformDialog.hpp"
#include "app/TransformService.hpp"
namespace studio {
TransformDialog::TransformDialog(QWidget *parent) : QDialog(parent) {
    setWindowTitle("坐标与时钟换算");
    resize(1000, 660);
    auto layout = new QVBoxLayout(this);
    auto row = new QHBoxLayout;
    layout->addLayout(row);
    auto button = [&](QString text) {
        auto b = new QPushButton(text);
        row->addWidget(b);
        return b;
    };
    auto load = button("打开换算配置…");
    auto run = button("计算");
    run->setObjectName("primary");
    row->addSpacing(15);
    row->addWidget(new QLabel("参考坐标系"));
    reference = new QComboBox;
    reference->setObjectName("referenceFrame");
    row->addWidget(reference);
    row->addStretch();
    copy = button("复制结果");
    save = button("导出 JSON…");
    copy->setEnabled(false);
    save->setEnabled(false);
    layout->addWidget(new QLabel(
        "左侧输入配置，右侧显示派生值。矩阵左乘列向量，四元数顺序 xyzw。时间按纳秒十进制字符串读取。"));
    auto split = new QSplitter;
    layout->addWidget(split, 1);
    input = new QPlainTextEdit;
    input->setObjectName("transformInput");
    input->setPlaceholderText("打开 JSON 配置，或粘贴已有外参、时钟分段与待换算观测…");
    result = new QPlainTextEdit;
    result->setObjectName("transformResult");
    result->setReadOnly(true);
    for (auto edit : {input, result}) {
        edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        edit->setLineWrapMode(QPlainTextEdit::NoWrap);
        split->addWidget(edit);
    }
    state = new QLabel;
    state->setWordWrap(true);
    state->setTextFormat(Qt::PlainText);
    layout->addWidget(state);
    auto invalidate = [this] {
        result->clear();
        copy->setEnabled(false);
        save->setEnabled(false);
        QSignalBlocker block(reference);
        reference->clear();
        reference->setEnabled(false);
        state->setText("仅换算已有参数，不参与求解或修改当前工程");
    };
    invalidate();
    connect(input, &QPlainTextEdit::textChanged, this, invalidate);
    connect(load, &QPushButton::clicked, this, [this] {
        QFile f(QFileDialog::getOpenFileName(this, "打开换算配置", {}, "配置 (*.json)"));
        if (f.fileName().isEmpty())
            return;
        if (!f.open(QIODevice::ReadOnly)) {
            state->setText(f.errorString());
            return;
        }
        input->setPlainText(QString::fromUtf8(f.readAll()));
        evaluate();
    });
    connect(run, &QPushButton::clicked, this, &TransformDialog::evaluate);
    connect(reference, &QComboBox::currentTextChanged, this, [this](QString id) {
        if (id.isEmpty())
            return;
        auto c = mono::J::parse(input->toPlainText().toStdString());
        c["reference_frame"] = id.toStdString();
        input->setPlainText(QString::fromStdString(c.dump(2)));
        evaluate();
    });
    connect(copy, &QPushButton::clicked, this,
            [this] { QApplication::clipboard()->setText(result->toPlainText()); });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "导出换算结果", "derived.json");
        if (path.isEmpty())
            return;
        QFile f(path);
        auto data = result->toPlainText().toUtf8();
        if (!f.open(QIODevice::NewOnly | QIODevice::WriteOnly) || f.write(data) != data.size() || !f.flush())
            state->setText("保存失败，请使用新文件名。" + f.errorString());
        else
            state->setText("已保存派生结果    /    " + path);
    });
}
void TransformDialog::evaluate() {
    try {
        auto c = mono::J::parse(input->toPlainText().toStdString());
        auto out = deriveTransforms(c);
        QSignalBlocker block(reference);
        reference->clear();
        for (auto &entry : out.at("frames").items())
            reference->addItem(QString::fromStdString(entry.key()));
        reference->setEnabled(reference->count() > 0);
        reference->setCurrentText(QString::fromStdString(c.value("reference_frame", "")));
        result->setPlainText(QString::fromStdString(out.dump(2)));
        state->setText(
            QString("派生结果    /    %1 个坐标系    ·    %2 个时间戳    ·    %3 个点时刻    /    未执行标定")
                .arg(reference->count())
                .arg(out.at("samples").size())
                .arg(out.at("point_times_ns").size()));
        save->setEnabled(true);
        copy->setEnabled(true);
    } catch (const std::exception &e) {
        result->clear();
        copy->setEnabled(false);
        save->setEnabled(false);
        state->setText("配置无效    /    " + QString::fromUtf8(e.what()));
    }
}
} // namespace studio
