"""Sign-in dialog: server address, e-mail and password.

The password is sent once and never stored. The dialog stays open with the
server's answer until sign-in succeeds or the user closes it. The e-mail and,
for development, the password can be filled in from the environment
(AMO_FMS_EMAIL, AMO_FMS_PASSWORD: the same names the amo-fms CLI reads).
"""

from __future__ import annotations

from PyQt6.QtWidgets import (
    QDialog,
    QFormLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
)

from amo_admin.api import FmsApi
from amo_admin.net.client import Server
from amo_admin.ui import labels


class LoginDialog(QDialog):
    def __init__(
        self,
        api: FmsApi,
        server: Server,
        parent=None,
        email: str = '',
        password: str = '',
    ) -> None:
        super().__init__(parent)
        self.api = api
        self.setWindowTitle('AMoDE 관제 로그인')
        self.host = QLineEdit(server.host)
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(server.port)
        self.email = QLineEdit(email)
        self.email.setPlaceholderText('ops@example.com')
        self.password = QLineEdit(password)
        self.password.setEchoMode(QLineEdit.EchoMode.Password)
        self.message = QLabel('')
        self.message.setObjectName('bad')
        self.message.setWordWrap(True)
        self.submit = QPushButton('로그인')
        self.submit.setDefault(True)
        self.submit.clicked.connect(self._sign_in)
        form = QFormLayout()
        form.addRow('서버', self.host)
        form.addRow('포트', self.port)
        form.addRow('이메일', self.email)
        form.addRow('비밀번호', self.password)
        layout = QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(self.message)
        layout.addWidget(self.submit)
        api.signed_in.connect(self._on_signed_in)
        api.sign_in_failed.connect(self._on_failed)

    def done(self, result: int) -> None:
        # The API outlives the dialog: stop listening when the dialog closes.
        self.api.signed_in.disconnect(self._on_signed_in)
        self.api.sign_in_failed.disconnect(self._on_failed)
        super().done(result)

    def _sign_in(self) -> None:
        if not self.email.text().strip() or not self.password.text():
            self.message.setText('이메일과 비밀번호를 넣으세요.')
            return
        self.submit.setEnabled(False)
        self.message.setText('')
        server = Server(self.host.text().strip() or '127.0.0.1', self.port.value())
        self.api.sign_in(server, self.email.text().strip(), self.password.text())

    def _on_signed_in(self, _account: dict) -> None:
        self.password.clear()
        self.submit.setEnabled(True)
        self.accept()

    def _on_failed(self, code: str) -> None:
        self.submit.setEnabled(True)
        self.message.setText(labels.detail(code))
