#!/usr/bin/env bash
set -euo pipefail

app=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
bundle=$(dirname -- "$app")
mscli=/unitree/sbin/mscli
service=video_hub_pc4
urdf="$HOME/g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf"
sdk="$HOME/unitree_sdk2_python"
model="$bundle/models/hand_landmarker.task"
python="$bundle/python/bin/python3.12"
capture="$app/capture_diagnostics"
mode=${1-}
prior=${2-}
positions=(1 2 3)

fail() {
    printf 'Захват отменён: %s\n' "$*" >&2
    exit 1
}

if [[ $mode == --once || $mode == --live ]]; then
    run=''
    exec 3>&1
    exec 1>&2
    finish_once() {
        local result=$?
        if [[ -n $run ]]; then
            rm -rf -- "$run" || true
        fi
        if (( result != 0 )) && [[ $mode == --once ]]; then
            printf '{"frame_id":"base_link","status":"error"}\n' >&3
        fi
    }
    trap finish_once EXIT
fi

case "$mode" in
    ""|--probe|--once|--live) [[ $# -le 1 ]] || fail 'лишние аргументы' ;;
    --replay|--replace-third) [[ $# -eq 2 && -d $prior ]] || fail 'укажите папку существующего прогона' ;;
    *) fail 'допустимы --once, --live, --probe, --replay RUN и --replace-third RUN' ;;
esac
if [[ $mode == --replace-third ]]; then positions=(3); fi
if [[ -n $prior ]]; then
    prior=$(realpath -- "$prior")
    for i in 1 2 3; do
        [[ $mode == --replace-third && $i == 3 ]] && continue
        [[ -r $prior/pose$i.rgbd && -r $prior/pose$i.waist.json ]] ||
            fail "в предыдущем прогоне нет записи положения $i"
    done
fi
[[ -x $python && -r $urdf && -r $model ]] ||
    fail 'отсутствует Python, URDF или модель ладони'

if [[ $mode == --once || $mode == --live ]]; then
    run=$(mktemp -d "$app/once.XXXXXX")
else
    run=$(mktemp -d "$app/run.XXXXXX")
    printf 'Результаты сохраняются в %s\n' "$run"
fi

if [[ $mode != --replay ]]; then
[[ -t 0 ]] || fail 'нужен интерактивный SSH с опцией -t'
[[ -x $capture ]] || fail 'отсутствует исполняемый файл захвата'
[[ -d $sdk/unitree_sdk2py ]] || fail 'не найден установленный Unitree SDK'

shopt -s nullglob
serials=()
for usb in /sys/bus/usb/devices/*; do
    [[ -r $usb/idVendor && -r $usb/idProduct && -r $usb/serial ]] || continue
    if [[ $(< "$usb/idVendor") == 8086 && $(< "$usb/idProduct") == 0b3a ]]; then
        serials+=("$(< "$usb/serial")")
    fi
done
(( ${#serials[@]} == 1 )) || fail "нужна одна USB-камера D435i, обнаружено: ${#serials[@]}"
serial=${serials[0]}
[[ -n $serial ]] || fail 'не удалось прочитать серийный номер D435i'

video_nodes=()
for video in /sys/class/video4linux/video*; do
    parent=$(readlink -f -- "$video/device") || continue
    while [[ $parent == /sys/* ]]; do
        if [[ -r $parent/serial ]]; then
            if [[ $(< "$parent/serial") == "$serial" && -c /dev/${video##*/} ]]; then
                video_nodes+=("/dev/${video##*/}")
            fi
            break
        fi
        parent=${parent%/*}
    done
done
(( ${#video_nodes[@]} > 0 )) ||
    fail "камера D435i $serial не обнаружена как видеоустройство"

sudo -v || fail 'проверка доступа sudo не прошла'
before=$(sudo -n fuser -v "${video_nodes[@]}" 2>&1) ||
    fail "владелец видеоустройства не подтверждён: ${before:-список пуст}"
printf '%s\n' "$before"
grep -qw 'videohub_pc4' <<< "$before" ||
    fail 'штатный процесс видеосервиса не держит выбранную камеру'
printf 'Проверены видеоустройства D435i, USB-серийник %s\n' "$serial"
if [[ $mode == --once ]]; then
    read -r -p 'Если G1 зафиксирован и видео работает, покажите ладонь и нажмите Enter. '
elif [[ $mode == --live ]]; then
    read -r -p 'Если G1 зафиксирован и штатное видео можно временно прервать, нажмите Enter. Ctrl+C завершает поток. '
else
    read -r -p 'Если G1 зафиксирован и штатное видео сейчас работает, нажмите Enter. Ctrl+C отменяет. '
fi

(
    pose_pid=''
    keepalive_pid=''
    restore_video() {
        local result=$?
        trap - EXIT
        if [[ -n $keepalive_pid ]]; then kill "$keepalive_pid" 2>/dev/null || true; fi
        if [[ -n $pose_pid ]]; then kill "$pose_pid" 2>/dev/null || true; fi
        printf '\nВосстанавливаем штатное видео с головы\n'
        if ! sudo -n timeout --kill-after=2s 8s "$mscli" startservice "$service"; then
            printf 'Восстановление не подтверждено. Запустите video_hub_pc4 вручную.\n' >&2
            exit 1
        fi
        sudo -n timeout 5s "$mscli" getservice "$service" || true
        exit "$result"
    }
    trap restore_video EXIT
    trap 'exit 130' INT
    trap 'exit 129' HUP
    trap 'exit 143' TERM

    stop_status=0
    sudo -n timeout --kill-after=2s 8s "$mscli" stopservice "$service" || stop_status=$?
    if [[ $stop_status -ne 0 && $stop_status -ne 1 ]]; then
        printf 'Остановка не подтверждена (%s)\n' "$stop_status" >&2
        exit 1
    fi
    sleep 2
    owner_status=0
    owners=$(sudo -n fuser "${video_nodes[@]}" 2>&1) || owner_status=$?
    if [[ $owner_status -ne 1 || -n $owners ]]; then
        printf 'Свободный доступ к камере не подтверждён: %s\n' "$owners" >&2
        exit 1
    fi
    if [[ $mode == --probe ]]; then
        timeout --kill-after=3s 15s nice -n 15 "$capture" 1 > "$run/probe.rgbd"
        exit
    fi
    if [[ $mode == --live ]]; then
        PYTHONPATH="$sdk" /usr/bin/python3 -B "$app/waist_live.py" "$run/waist.json" &
        pose_pid=$!
        for (( attempt=0; attempt<25; attempt++ )); do
            [[ -s $run/waist.json ]] && break
            sleep 0.2
        done
        [[ -s $run/waist.json ]] || fail 'не получена телеметрия пояса'
        (
            while sleep 20; do
                if ! sudo -n -v; then
                    kill "$pose_pid" 2>/dev/null || true
                    break
                fi
            done
        ) &
        keepalive_pid=$!
        live=(--model "$model" --urdf "$urdf" --waist "$run/waist.json")
        live+=(--zone-min 0.29 -0.17 0.11 --zone-max 0.47 0.18 0.285)
        nice -n 10 "$capture" 0 |
            nice -n 10 env PYTHONPATH="$bundle/site" PYTHONNOUSERSITE=1 MPLCONFIGDIR="$run/mpl-cache" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$python" -B "$app/live_palm.py" "${live[@]}" >&3
        exit
    fi
    recorder=(/usr/bin/python3 -B "$app/record_pose.py" --capture "$capture")
    if [[ $mode == --once ]]; then
        timeout --kill-after=3s 27s nice -n 15 env PYTHONPATH="$sdk" "${recorder[@]}" --frames 1 "$run/palm.rgbd"
        exit
    fi

    prompts=(
        'Ладонь перед роботом, немного слева от его центра'
        'Сместите ладонь ещё влево не менее чем на 5 см'
        'Перенесите ладонь на 8–10 см ближе к G1 относительно первой позы и немного поверните её к камере'
    )
    for i in "${positions[@]}"; do
        if ! read -r -t 20 -p "Положение $i. ${prompts[i-1]}. Enter запускает запись. "; then
            printf '\nВремя ожидания истекло или запись отменена\n' >&2
            exit 1
        fi
        printf 'Удерживайте положение до надписи «Кадры записаны».\n'
        timeout --kill-after=3s 27s nice -n 15 env PYTHONPATH="$sdk" "${recorder[@]}" --frames 30 "$run/pose$i.rgbd"
        printf 'Кадры записаны.\n'
    done
)

printf 'Проверьте, что живое изображение с головы вернулось.\n'
fi
if [[ $mode == --live ]]; then exit; fi
palm() {
    local options=(PYTHONPATH="$bundle/site" PYTHONNOUSERSITE=1 MPLCONFIGDIR="$run/mpl-cache")
    options+=(OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1)
    timeout --kill-after=3s 110s nice -n 15 env "${options[@]}" "$python" -B "$app/palm.py" "$@"
}

if [[ $mode == --probe ]]; then
    palm probe --input "$run/probe.rgbd"
    exit
fi

zone=(--zone-min 0.29 -0.17 0.11 --zone-max 0.47 0.18 0.285)
if [[ $mode == --once ]]; then
    palm nominal --input "$run/palm.rgbd" --urdf "$urdf" --telemetry "$run/palm.waist.json" "${zone[@]}" "$run/calibration.json" > /dev/null
    result=$(palm detect --input "$run/palm.rgbd" --model "$model" --calibration "$run/calibration.json")
    [[ -n $result && $result != *$'\n'* ]] || fail 'для одного кадра ожидалась одна строка результата'
    printf '%s\n' "$result" >&3
    exit
fi

for i in 1 2 3; do
    clip="$run/pose$i"
    src="$clip"
    if [[ $mode == --replay || ( $mode == --replace-third && $i != 3 ) ]]; then
        src="$prior/pose$i"
    fi
    palm nominal --input "$src.rgbd" --urdf "$urdf" --telemetry "$src.waist.json" "${zone[@]}" "$clip.calibration.json" > "$clip.geometry.json"
    palm detect --input "$src.rgbd" --model "$model" --calibration "$clip.calibration.json" > "$clip.jsonl"
done
palm check "$run/pose1.jsonl" "$run/pose2.jsonl" "$run/pose3.jsonl"
