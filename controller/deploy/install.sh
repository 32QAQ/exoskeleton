#!/bin/sh
set -eu
cd /home/sunrise/HighTorqueConsole_RDK
chmod 755 deploy/can-up.sh
mkdir -p logs /home/sunrise/.local/share/applications
install -m 644 deploy/rdk-motor-console.desktop /home/sunrise/.local/share/applications/rdk-motor-console.desktop
if [ -d /home/sunrise/Desktop ]; then
    install -m 755 deploy/rdk-motor-console.desktop /home/sunrise/Desktop/rdk-motor-console.desktop
    gio set /home/sunrise/Desktop/rdk-motor-console.desktop metadata::trusted true 2>/dev/null || true
fi
sudo -n install -m 644 deploy/hightorque-rdk-console.service /etc/systemd/system/hightorque-rdk-console.service
sudo -n install -m 644 deploy/hightorque-rdk-can.service /etc/systemd/system/hightorque-rdk-can.service
sudo -n systemctl daemon-reload
sudo -n systemctl enable --now hightorque-rdk-can.service
sudo -n systemctl enable --now hightorque-rdk-console.service
systemctl is-enabled hightorque-rdk-console.service
systemctl is-active hightorque-rdk-console.service
