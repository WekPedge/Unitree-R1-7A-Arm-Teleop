"""Read-only Qt monitor. The teleoperation terminal owns all keyboard input."""

import math
import time

from PyQt5.QtCore import QBuffer, QIODevice, Qt, QTimer
from PyQt5.QtGui import QFont, QImageReader, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QGridLayout, QHBoxLayout, QLabel, QSizePolicy,
    QVBoxLayout, QWidget,
)


# name, state colour, terminal hint
STATES = {
    'WAITING': ('等待接管', '#efc679', 'Enter  开始遥操作'),
    'READY': ('准备就绪', '#65dbb0', '空格  开始录制'),
    'RECORDING': ('录制中', '#ff817c', '空格  停止并导出'),
    'REVIEW': ('确认上条', '#89bdff', '空格  保留并录下一条      D  删除上条'),
    'FINISHING': ('正在结束', '#efc679', '正在完成本次采集'),
}
INTENT = {-1: '闭合 / 夹持', 0: '撤力', 1: '张开'}
MUTED = '#9faebf'
LIGHT = '#e7edf5'
MINT = '#65dbb0'


def label(text='', size=14, colour=LIGHT, weight=400):
    item = QLabel(text)
    item.setTextFormat(Qt.PlainText)
    item.setFocusPolicy(Qt.NoFocus)
    weight_name = 'bold' if weight >= 600 else 'normal'
    item.setStyleSheet(f'color:{colour}; font-size:{size}px; font-weight:{weight_name}')
    return item


class CameraPane(QVBoxLayout):
    def __init__(self, name):
        super().__init__()
        self.setSpacing(6)
        header = QHBoxLayout()
        header.addWidget(label(name, 16, LIGHT, 600))
        header.addStretch()
        self.info = label(colour=MUTED)
        header.addWidget(self.info)
        self.addLayout(header)
        self.image = label(size=17, colour=MUTED)
        self.image.setStyleSheet('background:#090c10; color:#b0bdcc; font-size:17px;')
        self.image.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.image.setAlignment(Qt.AlignCenter)
        self.addWidget(self.image, 1)
        self.last = None

    def update_frame(self, frame, fps, now):
        if not frame or now - frame[0] > 1_000_000_000:
            self.image.setText('画面中断，等待重连' if frame else '等待相机出图')
            self.info.setText('暂无信号')
            self.last = None
            return
        stamp, seq, jpeg = frame
        tag = (stamp, seq, self.image.width(), self.image.height())
        if self.last == tag:
            return
        self.last = tag
        # Request just the display size from libjpeg. Original JPEGs are kept
        # by the recorder independently of the preview cadence or window size.
        source = QBuffer()
        source.setData(jpeg)
        source.open(QIODevice.ReadOnly)
        decoder = QImageReader(source, b'jpeg')
        size = decoder.size()
        decoder.setScaledSize(size.scaled(self.image.size(), Qt.KeepAspectRatio))
        img = decoder.read()
        if img.isNull():
            self.image.setText('图像解码失败')
            self.info.setText(f'帧号 {seq}')
            return
        self.image.setPixmap(QPixmap.fromImage(img))
        self.info.setText(f'{size.width()} × {size.height()}     {fps:.1f} fps')


class Preview(QWidget):
    def __init__(self, snapshot, done):
        super().__init__(None, Qt.Window | Qt.WindowDoesNotAcceptFocus)
        self.snapshot, self.done = snapshot, done
        self.setWindowTitle('R1-7A · 数采预览')
        self.setAttribute(Qt.WA_ShowWithoutActivating)
        self.setFocusPolicy(Qt.NoFocus)
        self.setStyleSheet('background:#141922; color:#e7edf5')
        self.setFont(QFont('Noto Sans CJK SC', 10))
        outer = QVBoxLayout(self)
        outer.setContentsMargins(20, 13, 20, 12)
        outer.setSpacing(10)

        header = QHBoxLayout()
        header.setSpacing(18)
        self.title = label('R1-7A   /   示范采集', 18, LIGHT, 700)
        self.skew = label(colour=MUTED)
        self.state = label()
        self.episode = label(size=16)
        self.clock = label(size=18, weight=600)
        self.saved = label(colour=MUTED)
        header.addWidget(self.title)
        header.addWidget(self.skew)
        header.addStretch()
        for widget in (self.state, self.episode, self.clock, self.saved):
            header.addWidget(widget)
        outer.addLayout(header)

        views = QHBoxLayout()
        views.setSpacing(14)
        self.cameras = {'top': CameraPane('顶眼'), 'wrist': CameraPane('腕眼')}
        for pane in self.cameras.values():
            views.addLayout(pane, 1)
        outer.addLayout(views, 1)

        readings = QGridLayout()
        readings.setVerticalSpacing(2)
        self.values = []
        for col, name in enumerate([f'J{i}' for i in range(1, 8)] + ['夹爪行程', '夹爪意图']):
            item = label('—', 15, MINT if col == 8 else LIGHT)
            readings.addWidget(label(name, 12, MUTED), 0, col)
            readings.addWidget(item, 1, col)
            readings.setColumnStretch(col, 1)
            self.values.append(item)
        outer.addLayout(readings)
        self.notice = label(colour=MUTED)
        self.notice.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        outer.addWidget(self.notice)
        self.hint = label(colour='#bfcedf')
        outer.addWidget(self.hint)

        rect = QApplication.primaryScreen().availableGeometry()
        width = min(1500, rect.width() - 32)
        self.resize(width, min((width - 54) * 9 // 32 + 222, rect.height() - 70))
        self.move(rect.x() + (rect.width() - width) // 2, rect.y() + 30)
        self.previous_state = None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def closeEvent(self, event):
        # Keep the recorder event loop alive when the user dismisses the window.
        event.ignore()
        self.hide()

    def refresh(self):
        if self.done.is_set():
            self.timer.stop()
            self.hide()
            QApplication.quit()
            return
        if not self.isVisible() or self.isMinimized():
            return
        stats = self.snapshot()
        now = time.time_ns()
        for role, pane in self.cameras.items():
            pane.update_frame(stats['frames'].get(role), stats['fps'].get(role) or 0., now)
        skew = stats.get('skew_ms')
        fresh = all(p.last is not None for p in self.cameras.values())
        self.skew.setText(f'双摄时间差  {skew:.1f} ms' if fresh and skew is not None else '')
        state = stats['state']
        if state != self.previous_state:
            self.previous_state = state
            text, colour, hint = STATES[state]
            self.state.setText('●  ' + text)
            self.state.setStyleSheet(f'color:{colour}; font-weight:600; font-size:16px')
            if state in ('READY', 'RECORDING', 'REVIEW'):
                hint += '      Q / W  夹爪      Enter  结束'
            self.hint.setText('终端操作      ' + hint)
            self.title.setText('R1-7A   /   示范采集' + ('   ·   仿真' if stats['sim'] else ''))
        self.episode.setText(f"第 {stats['number']:03d} 条" if stats['number'] else '待录制')
        minutes, seconds = divmod(int(stats['elapsed'] * 10), 600)
        self.clock.setText(f'{minutes:02d}:{seconds // 10:02d}.{seconds % 10}')
        self.saved.setText(f"已保存 {stats['saved']} 条")
        q = stats['positions']
        for i, widget in enumerate(self.values[:8]):
            widget.setText('—' if len(q) < 8 else
                           (f'{math.degrees(q[i]):+.1f}°' if i < 7 else f'{q[7] * 1000:.1f} mm'))
        self.values[8].setText(INTENT.get(stats['intent'], '—'))
        msg = stats['notice'] or '请在遥操终端操作，关闭本窗口不影响录制。'
        self.notice.setToolTip(msg)
        self.notice.setText(self.notice.fontMetrics().elidedText(msg, Qt.ElideMiddle, self.notice.width()))


def run_viewer(snapshot, done):
    app = QApplication.instance() or QApplication(['r1-collector'])
    app.setQuitOnLastWindowClosed(False)
    window = Preview(snapshot, done)
    window.show()
    app.exec_()
    window.deleteLater()
