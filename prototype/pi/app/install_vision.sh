#!/bin/bash
# A lancer sur le Pi, SANS sudo :  bash install_vision.sh   (le mot de passe sudo est demande quand il faut).
# Installe le service "vision" (camera + YOLOv8n) a cote de ton service lidar-tg30. Ne touche pas au LiDAR.
set -u
A=~/lidar-tg30/app
mkdir -p "$A/models"
B="$A/sauvegarde-vision-$(date +%Y%m%d-%H%M%S)"; mkdir -p "$B"
cp "$A/lidar_server.py" "$A/viewer.html" "$B/" 2>/dev/null

echo "== 1/4 fichiers =="
for f in lidar_server.py viewer.html vision_service.py; do
  [ -f ~/$f ] && mv ~/$f "$A/$f" && echo "  $f installe"
done
[ -f ~/yolov8n.onnx ] && mv ~/yolov8n.onnx "$A/models/yolov8n.onnx" && echo "  modele installe"
if ! ~/lidar-tg30/venv/bin/python -m py_compile "$A/lidar_server.py"; then
  echo "ERREUR lidar_server.py invalide : ancienne version remise"; cp "$B/lidar_server.py" "$A/"; exit 1
fi

echo "== 2/4 paquets camera / vision =="
check() { python3 -c "import cv2, numpy; from picamera2 import Picamera2" >/dev/null 2>&1; }
if ! check; then
  if curl -sI -m 6 https://deb.debian.org >/dev/null 2>&1; then
    D=$(curl -sI -m 6 https://deb.debian.org | grep -i '^date:' | cut -d' ' -f2- | tr -d '\r')
    [ -n "$D" ] && sudo date -s "$D" >/dev/null && echo "  horloge du Pi remise a l'heure : $D"
    sudo dpkg --configure -a                      # termine une installation interrompue (coupure Wi-Fi)
    sudo apt-get update -y
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -f -y
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y python3-opencv python3-picamera2 python3-numpy
  else
    echo "  PAS D'INTERNET sur le Pi. Eteins le Pi, rallume-le PRES DE TA BOX (il rejoint alors son Wi-Fi habituel"
    echo "  au lieu de creer LIDAR-ROBOT), attends 1 min, puis relance : bash install_vision.sh"
    echo "  (le service est quand meme installe ; il demarrera des que les paquets seront la)"
  fi
fi
if check; then echo "  paquets vision OK (opencv $(python3 -c 'import cv2;print(cv2.__version__)'))"; else echo "  paquets vision TOUJOURS ABSENTS"; fi

echo "== 3/4 service vision =="
sudo usermod -aG video "$USER" 2>/dev/null
sudo tee /etc/systemd/system/vision.service >/dev/null <<UNIT
[Unit]
Description=Living Map vision (camera + YOLOv8n)
After=lidar-tg30.service network.target

[Service]
User=$USER
SupplementaryGroups=video
WorkingDirectory=$A
ExecStart=/usr/bin/python3 $A/vision_service.py
Restart=always
RestartSec=5
MemoryMax=450M

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable vision.service >/dev/null 2>&1

echo "== 4/4 redemarrage =="
sudo systemctl restart lidar-tg30
sleep 3
sudo systemctl restart vision
sleep 12
{
  echo "lidar-tg30 : $(systemctl is-active lidar-tg30)   vision : $(systemctl is-active vision)"
  echo; journalctl -u vision -n 12 --no-pager
  echo; curl -s localhost:8081/status | head -c 300; echo
  echo; curl -s localhost:8080/api/events; echo
  echo; free -m | head -2
} 2>&1 | tee ~/lidar-tg30/maj_vision.txt
