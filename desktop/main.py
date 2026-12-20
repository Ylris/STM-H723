from MainController import MainWindowController
from PyQt5 import QtWidgets

if __name__ == "__main__":
    import sys

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    window = MainWindowController()
    window.show()
    sys.exit(app.exec_())
