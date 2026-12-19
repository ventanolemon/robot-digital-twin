"""Единый вход в 4WD. Одна сцена, один сервер, переключение стендов без iframe."""
from run_viewer import main

if __name__ == '__main__':
    raise SystemExit(main(default_port=8779, default_stand='empty'))
