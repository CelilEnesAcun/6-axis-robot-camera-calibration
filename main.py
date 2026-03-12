import sys
from PyQt5.QtWidgets import QApplication
from arayuz import AnaUygulama

def main():
    app = QApplication(sys.argv)
    
    pencere = AnaUygulama()
    pencere.show()
    
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()