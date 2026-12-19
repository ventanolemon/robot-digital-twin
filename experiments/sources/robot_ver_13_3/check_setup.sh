#!/bin/bash
echo "== Модель платы =="
tr -d '\0' < /proc/device-tree/model; echo

echo "== ОС =="
. /etc/os-release; echo "$PRETTY_NAME"

echo "== Питание (0x0 = всё хорошо) =="
vcgencmd get_throttled

echo "== PySerial =="
python3 -c "import serial; print('OK, версия', serial.__version__)" 2>&1

echo "== Arduino в списке USB =="
lsusb | grep -i -E "arduino|2341|1a86|ch340|ftdi" || echo "Arduino не найдена"

echo "== Последовательные порты =="
ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "портов нет"

echo "== Права на порт (группа dialout) =="
groups | grep -q dialout && echo "OK" || echo "нет, выполни: sudo usermod -aG dialout $USER и перезайди"
