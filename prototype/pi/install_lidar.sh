#!/usr/bin/env bash
# Installation et test du YDLIDAR TG30 sur Raspberry Pi (projet lidar-tg30).
# A lancer SANS sudo :  bash install_lidar.sh
# Le mot de passe sudo est demande une seule fois, localement, dans ce terminal.
# Ne touche qu'a : ~/lidar-tg30, /etc/udev/rules.d/99-ydlidar-tg30.rules,
# /etc/systemd/system/lidar-tg30.service, /usr/local/bin/lidar-tg30, et aux paquets apt listes.

set -u
TEST_SECONDS=${TEST_SECONDS:-120}   # duree de mesure (apres 15 s de chauffe)
HTTP_PORT=${HTTP_PORT:-8080}
APP_USER="$(id -un)"
PROJ="$HOME/lidar-tg30"
APP="$PROJ/app"
SDK="$PROJ/YDLidar-SDK"
VENV="$PROJ/venv"
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPORT="$PROJ/rapport_installation.txt"
LOG="$PROJ/install.log"

if [ "$(id -u)" = "0" ]; then
  echo "Lance ce script sans sudo : bash install_lidar.sh"; exit 1
fi

# Une ancienne version de l'installateur a pu deposer un FICHIER ~/lidar-tg30 (commande de pilotage)
# a la place du dossier du projet : on le met de cote au lieu de l'effacer.
if [ -e "$PROJ" ] && [ ! -d "$PROJ" ]; then
  BAK="$HOME/lidar-tg30.fichier-$(date +%Y%m%d-%H%M%S).bak"
  mv "$PROJ" "$BAK" && echo "Ancien fichier ~/lidar-tg30 deplace vers $BAK"
fi
mkdir -p "$APP" || { echo "Impossible de creer $APP, arret."; exit 1; }
: > "$REPORT" || { echo "Impossible d'ecrire $REPORT, arret."; exit 1; }
exec > >(tee -a "$LOG") 2>&1

say()     { echo "$*"; echo "$*" >> "$REPORT"; }
section() { say ""; say "=== $* ==="; }
rep()     { "$@" 2>&1 | tee -a "$REPORT"; }
STEP_FAIL=()
fail()    { say "ECHEC : $*"; STEP_FAIL+=("$*"); }

section "Debut $(date '+%Y-%m-%d %H:%M:%S')"
echo "Le mot de passe de $APP_USER va etre demande une fois (saisie locale, invisible)."
sudo -v || { say "sudo refuse, arret."; exit 1; }
( while true; do sudo -n true 2>/dev/null; sleep 50; kill -0 "$$" 2>/dev/null || exit; done ) &
KEEPALIVE=$!
trap 'kill $KEEPALIVE 2>/dev/null' EXIT

# ---------------------------------------------------------------- 1. systeme
section "1. Systeme existant (rien n'est supprime)"
say "Hote        : $(hostname)"
say "Modele      : $(tr -d '\0' < /proc/device-tree/model 2>/dev/null)"
say "OS          : $(. /etc/os-release; echo "$PRETTY_NAME")"
say "Noyau/arch  : $(uname -r) / $(uname -m) (userland $(dpkg --print-architecture 2>/dev/null))"
say "Cible boot  : $(systemctl get-default)"
say "Python      : $(python3 --version 2>&1)"
rep free -m
rep df -h /
say "IP locales  : $(hostname -I)"
say "Contenu de ~ (conserve) : $(ls -A "$HOME" | tr '\n' ' ')"
command -v apt-get >/dev/null || { fail "apt-get absent : systeme non pris en charge"; exit 1; }

# ---------------------------------------------------------------- 2. fichiers
section "2. Fichiers du projet"
for f in lidar_server.py viewer.html lidar-tg30.sh install_lidar.sh; do
  if [ -f "$SRC/$f" ] && [ "$SRC/$f" != "$APP/$f" ]; then cp -f "$SRC/$f" "$APP/$f"; fi
done
for f in lidar_server.py viewer.html lidar-tg30.sh; do
  [ -f "$APP/$f" ] || { fail "fichier manquant : $f"; exit 1; }
done
# nettoyage des copies deposees dans ~ par l'installateur Windows (uniquement nos fichiers)
if [ "$SRC" = "$HOME" ]; then
  rm -f "$HOME/lidar_server.py" "$HOME/viewer.html" "$HOME/lidar-tg30.sh" "$HOME/install_lidar.sh"
fi
chmod +x "$APP/lidar-tg30.sh" "$APP/lidar_server.py"
say "Application : $APP ($(ls "$APP" | tr '\n' ' '))"

# ---------------------------------------------------------------- 2b. heure + Internet
section "2b. Heure et acces Internet"
say "Heure du Pi : $(date '+%Y-%m-%d %H:%M:%S %Z')  (synchro NTP : $(timedatectl show -p NTPSynchronized --value 2>/dev/null))"
net_ok() { curl -s -o /dev/null --max-time 10 -k https://github.com; }
if net_ok; then
  say "Internet : OK (github.com joignable)"
else
  say "Pas d'acces Internet par le cable (normal en liaison directe avec le PC)."
  say "Routes : $(ip route | tr '\n' ';')"
  if command -v nmcli >/dev/null; then
    say "Connexion du Wi-Fi du Pi pour le telechargement (le cable reste utilise pour le PC)."
    sudo rfkill unblock wifi 2>/dev/null
    if command -v raspi-config >/dev/null && [ -z "$(sudo raspi-config nonint get_wifi_country 2>/dev/null)" ]; then
      sudo raspi-config nonint do_wifi_country TN && say "Pays Wi-Fi regle sur TN (Tunisie)"
    fi
    sudo nmcli radio wifi on 2>/dev/null
    for TRY in 1 2 3; do
      sudo nmcli dev wifi rescan 2>/dev/null; sleep 4
      echo ""
      echo "Reseaux Wi-Fi visibles par le Pi :"
      nmcli -f SSID,SIGNAL,SECURITY dev wifi list 2>/dev/null | head -n 15
      echo ""
      read -r -p "Nom EXACT du Wi-Fi a utiliser (Entree vide = abandonner) : " SSID
      [ -z "$SSID" ] && break
      echo "Mot de passe du Wi-Fi \"$SSID\" (saisie locale, invisible) :"
      read -r -s WIFIPW; echo
      if sudo nmcli dev wifi connect "$SSID" password "$WIFIPW" >/dev/null 2>&1; then
        unset WIFIPW
        say "Wi-Fi connecte : $SSID ($(hostname -I))"
        for i in 1 2 3 4 5 6; do net_ok && break; sleep 3; done
        net_ok && break
        say "Connecte au Wi-Fi mais toujours pas d'Internet."
      else
        unset WIFIPW
        echo "Connexion refusee (nom ou mot de passe incorrect ?). Nouvel essai ($TRY/3)."
      fi
    done
  fi
  if net_ok; then
    say "Internet : OK via Wi-Fi"
  else
    fail "pas d'acces Internet depuis le Pi"
    rep cat /etc/resolv.conf
    say "Impossible de telecharger le SDK sans Internet : arret."
    exit 1
  fi
fi
# Une heure fausse fait echouer apt ("Release file ... is not valid yet") et HTTPS.
NET_DATE=$(curl -sI --max-time 10 -k https://github.com | tr -d '\r' | awk -F': ' 'tolower($1)=="date"{print $2}')
if [ -n "$NET_DATE" ]; then
  DIFF=$(( $(date -d "$NET_DATE" +%s) - $(date +%s) ))
  if [ "${DIFF#-}" -gt 300 ]; then
    sudo timedatectl set-ntp true 2>/dev/null
    sudo date -s "$NET_DATE" >/dev/null && say "Heure corrigee (decalage de ${DIFF} s) : $(date '+%Y-%m-%d %H:%M:%S %Z')"
  else
    say "Heure correcte (ecart ${DIFF} s)"
  fi
fi

# ---------------------------------------------------------------- 3. paquets
section "3. Dependances apt"
PKGS="git cmake pkg-config build-essential swig python3-dev python3-venv python3-pip curl usbutils"
sudo apt-get update -q >/dev/null 2>&1 || say "(apt-get update a signale une erreur, on continue)"
if sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q $PKGS >>"$LOG" 2>&1; then
  say "OK : $PKGS"
  say "swig : $(swig -version 2>/dev/null | grep -i version | head -1)"
  say "cmake: $(cmake --version | head -1)"
else
  fail "installation apt (voir $LOG)"
fi

# ---------------------------------------------------------------- 4. USB / port
section "4. Detection du LiDAR (adaptateur CP210x)"
rep lsusb
say "--- /dev/serial/by-id :"
rep ls -l /dev/serial/by-id/ 2>/dev/null || say "(aucun)"
say "--- noyau :"
sudo dmesg 2>/dev/null | grep -iE 'cp210|ttyUSB' | tail -n 8 | tee -a "$REPORT"
PORT=""
for p in /dev/serial/by-id/*Silicon_Labs* /dev/serial/by-id/*CP210* /dev/serial/by-id/*; do
  [ -e "$p" ] && { PORT="$p"; break; }
done
[ -z "$PORT" ] && [ -e /dev/ttyUSB0 ] && PORT=/dev/ttyUSB0
if [ -n "$PORT" ]; then
  say "Port retenu : $PORT -> $(readlink -f "$PORT")"
else
  fail "LiDAR non detecte sur l'USB du Pi (cable branche sur le Pi ? alimentation ?)"
fi
systemctl is-active --quiet ModemManager 2>/dev/null && say "ATTENTION : ModemManager actif (peut perturber les ports serie)"
dpkg -s brltty >/dev/null 2>&1 && say "ATTENTION : brltty installe (connu pour capturer les CP210x)"

# ---------------------------------------------------------------- 5. permissions
section "5. Permissions du port serie"
if id -nG "$APP_USER" | grep -qw dialout; then
  say "$APP_USER est deja dans le groupe dialout"
else
  sudo usermod -aG dialout "$APP_USER" && say "$APP_USER ajoute au groupe dialout"
fi
sudo tee /etc/udev/rules.d/99-ydlidar-tg30.rules >/dev/null <<'EOF'
# YDLIDAR TG30 via adaptateur Silicon Labs CP210x (projet lidar-tg30)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0660", GROUP:="dialout", SYMLINK+="ydlidar"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty
sleep 2
say "Regle udev : /etc/udev/rules.d/99-ydlidar-tg30.rules"
[ -n "$PORT" ] && rep ls -l "$(readlink -f "$PORT")" /dev/ydlidar

# ---------------------------------------------------------------- 6. SDK
section "6. SDK officiel YDLidar-SDK + module Python"
JOBS=2
AVAIL_MB=$(awk '/MemAvailable/{a=$2}/SwapFree/{s=$2}END{print int((a+s)/1024)}' /proc/meminfo)
[ "$AVAIL_MB" -lt 700 ] && JOBS=1
say "Memoire dispo (RAM+swap) : ${AVAIL_MB} Mo -> compilation avec $JOBS tache(s)"
# Un telechargement interrompu peut laisser un dossier incomplet : on le met de cote.
if [ -d "$SDK" ] && [ ! -f "$SDK/CMakeLists.txt" ]; then
  mv "$SDK" "$SDK.incomplet-$(date +%Y%m%d-%H%M%S)" && say "Dossier SDK incomplet mis de cote"
fi
if [ -f "$SDK/CMakeLists.txt" ] && [ -d "$SDK/.git" ]; then
  git -C "$SDK" pull -q --ff-only >>"$LOG" 2>&1 || say "(mise a jour du SDK impossible, version locale conservee)"
fi
TRY=0
while [ ! -f "$SDK/CMakeLists.txt" ] && [ $TRY -lt 3 ]; do
  TRY=$((TRY+1))
  rm -rf "$SDK.tmp"
  if git clone -q --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git "$SDK.tmp" >>"$LOG" 2>&1 \
     && [ -f "$SDK.tmp/CMakeLists.txt" ]; then
    mv "$SDK.tmp" "$SDK"
  else
    say "Telechargement git du SDK echoue (essai $TRY/3), essai par archive..."
    rm -rf "$SDK.tmp"; mkdir -p "$SDK.tmp"
    if curl -fsSL --retry 5 --retry-delay 3 --max-time 300 \
         https://github.com/YDLIDAR/YDLidar-SDK/archive/refs/heads/master.tar.gz \
         | tar -xz --strip-components=1 -C "$SDK.tmp" 2>>"$LOG" && [ -f "$SDK.tmp/CMakeLists.txt" ]; then
      mv "$SDK.tmp" "$SDK"
    else
      rm -rf "$SDK.tmp"; sleep 5
    fi
  fi
done
if [ -f "$SDK/CMakeLists.txt" ]; then
  say "SDK present : $(git -C "$SDK" log -1 --format='%h %ci' 2>/dev/null || echo 'archive master')"
else
  fail "telechargement du SDK impossible (reseau ?)"
fi

py_ok() { "$VENV/bin/python" -c "import ydlidar, sys; print('ydlidar importe depuis', ydlidar.__file__)" 2>&1; }
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
"$VENV/bin/pip" install -q --retries 10 --timeout 60 --upgrade pip setuptools wheel >>"$LOG" 2>&1
if py_ok >/dev/null 2>&1; then
  say "Module ydlidar deja installe"
else
  say "Compilation du SDK (5 a 25 min, ne pas interrompre)..."
  T0=$(date +%s)
  if CMAKE_BUILD_PARALLEL_LEVEL=$JOBS MAKEFLAGS="-j$JOBS" "$VENV/bin/pip" install --retries 10 --timeout 60 "$SDK" >>"$LOG" 2>&1; then
    say "pip install du SDK : OK en $(( $(date +%s) - T0 )) s"
  else
    say "pip install du SDK a echoue, essai via cmake + make install"
    mkdir -p "$SDK/build" && cd "$SDK/build" && cmake .. >>"$LOG" 2>&1 && make -j"$JOBS" >>"$LOG" 2>&1 \
      && sudo make install >>"$LOG" 2>&1 && sudo ldconfig
    cd "$HOME"
    rm -rf "$VENV" && python3 -m venv --system-site-packages "$VENV"
  fi
fi
if OUT=$(py_ok); then say "$OUT"; else fail "import ydlidar impossible : $OUT"; tail -n 30 "$LOG" >> "$REPORT"; fi

# ---------------------------------------------------------------- 7. config + service
section "7. Configuration, service et commande"
cat > "$PROJ/config.env" <<EOF
# Reglages du LiDAR TG30 (relancer avec : lidar-tg30 restart)
LIDAR_PORT=${PORT:-/dev/ydlidar}
LIDAR_BAUD=512000
LIDAR_FREQ=10
LIDAR_SAMPLE_RATE=20
HTTP_PORT=$HTTP_PORT
HTTP_BIND=0.0.0.0
EOF
say "$(grep -v '^#' "$PROJ/config.env" | tr '\n' ' ')"
sudo tee /etc/systemd/system/lidar-tg30.service >/dev/null <<EOF
[Unit]
Description=YDLIDAR TG30 - acquisition et affichage web (reseau local)
After=network-online.target
Wants=network-online.target

[Service]
User=$APP_USER
SupplementaryGroups=dialout
WorkingDirectory=$APP
EnvironmentFile=$PROJ/config.env
ExecStart=$VENV/bin/python -u $APP/lidar_server.py
Restart=on-failure
RestartSec=5
MemoryMax=350M
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
sudo install -m 755 "$APP/lidar-tg30.sh" /usr/local/bin/lidar-tg30
sudo systemctl daemon-reload
say "Service lidar-tg30 installe (demarrage auto NON active a ce stade), commande : lidar-tg30"

# ---------------------------------------------------------------- 8. test
section "8. Test reel du capteur (${TEST_SECONDS} s apres 15 s de chauffe)"
VERDICT="NON TESTE"
if [ -n "$PORT" ] && py_ok >/dev/null 2>&1; then
  START_TS=$(date '+%Y-%m-%d %H:%M:%S')
  sudo systemctl restart lidar-tg30
  sleep 15
  api() { curl -s --max-time 4 "http://127.0.0.1:$HTTP_PORT/api/$1"; }
  api stats > "$PROJ/.s0.json"
  say "t(s)  scans  echecs  reconn  points  freq_sdk  freq_mes  rss_Mo  ram_dispo_Mo  temp_C"
  ELAPSED=0
  while [ "$ELAPSED" -lt "$TEST_SECONDS" ]; do
    sleep 10; ELAPSED=$((ELAPSED+10))
    api stats | "$VENV/bin/python" -c "import json,sys
try: s=json.load(sys.stdin)
except Exception: print('$ELAPSED  serveur injoignable'); sys.exit()
print('%-5s %-6s %-7s %-7s %-7s %-9s %-9s %-7s %-13s %s'%('$ELAPSED',s['scans'],s['failures'],s['reconnects'],s['last_points'],s['sdk_hz'],s['measured_hz'],s['rss_mb'],s['mem_available_mb'],s['cpu_temp_c']))" | tee -a "$REPORT"
  done
  api stats > "$PROJ/.s1.json"
  HTTP_CODE=$(curl -s -o /dev/null -w '%{http_code}' --max-time 4 "http://127.0.0.1:$HTTP_PORT/")
  api scan >/dev/null; sleep 1.5; api scan > "$PROJ/.scan.json"
  say "--- Identite / messages du SDK pendant le test :"
  journalctl -u lidar-tg30 --since "$START_TS" --no-pager 2>/dev/null \
    | grep -iE 'model|firmware|hardware|serial|version|health|baud|sample|frequen|error|erreur|timeout|check|fail|echec' \
    | grep -v STATS | head -n 40 | sed 's/^/  /' | tee -a "$REPORT"
  say "--- Memoire du service (cgroup) : $(systemctl show -p MemoryCurrent --value lidar-tg30 | awk '{printf "%.1f Mo", $1/1048576}')"
  say "--- Page web : HTTP $HTTP_CODE"
  VERDICT=$("$VENV/bin/python" - "$PROJ/.s0.json" "$PROJ/.s1.json" "$PROJ/.scan.json" "$HTTP_CODE" <<'PY'
import json, sys
try:
    s0, s1 = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
except Exception as e:
    print("ECHEC (statistiques illisibles : %s)" % e); sys.exit()
try:
    pts = len(json.load(open(sys.argv[3])).get("pts", [])) // 2
except Exception:
    pts = 0
dt = s1["uptime_s"] - s0["uptime_s"]
ds = s1["scans"] - s0["scans"]; df = s1["failures"] - s0["failures"]; dr = s1["reconnects"] - s0["reconnects"]
rate = ds / dt if dt > 0 else 0
ratio = df / float(ds + df) if ds + df else 1.0
lines = ["Fenetre mesuree : %.0f s" % dt,
         "Scans recus : %d  -> %.2f scans/s (demande : %s Hz)" % (ds, rate, s1["requested_hz"]),
         "Echecs de lecture : %d (%.2f %%)   Reconnexions : %d   Echecs d'initialisation (total) : %d"
         % (df, ratio * 100, dr, s1["init_failures"]),
         "Points/scan (dernier) : %d   Points valides servis au navigateur : %d" % (s1["last_points"], pts),
         "Memoire du processus : %s Mo   RAM disponible : %s Mo" % (s1["rss_mb"], s1["mem_available_mb"])]
ok = (dt >= 60 and 7 <= rate <= 13 and ratio < 0.05 and dr == 0 and s1["last_points"] > 500
      and pts > 100 and sys.argv[4] == "200" and s1["rss_mb"] < 250)
lines.append("VERDICT : " + ("REUSSI" if ok else "A CORRIGER"))
print("\n".join(lines))
PY
)
  say "$VERDICT"
else
  say "Test impossible (LiDAR non detecte ou module ydlidar absent)."
fi

# ---------------------------------------------------------------- 9. demarrage auto
section "9. Demarrage automatique"
if echo "$VERDICT" | grep -q "VERDICT : REUSSI"; then
  sudo systemctl enable lidar-tg30 >/dev/null 2>&1 && say "Active (le service tourne et redemarrera au boot)."
else
  say "NON active car le test n'est pas reussi. Le service reste installe."
fi

section "Resume"
IP=$(hostname -I | awk '{print $1}')
say "Affichage : http://$(hostname).local:$HTTP_PORT   ou   http://$IP:$HTTP_PORT"
say "Etat du service : $(systemctl is-active lidar-tg30) / auto : $(systemctl is-enabled lidar-tg30 2>/dev/null)"
if [ ${#STEP_FAIL[@]} -gt 0 ]; then say "Etapes en echec : ${STEP_FAIL[*]}"; else say "Aucune etape en echec."; fi
say "Commandes : lidar-tg30 start | stop | restart | status | logs | enable | disable"
say "Journal complet : $LOG"
say "Fin $(date '+%Y-%m-%d %H:%M:%S')"
