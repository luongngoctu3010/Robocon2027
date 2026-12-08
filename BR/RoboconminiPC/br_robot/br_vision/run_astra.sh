#!/bin/bash
# Chay BR vision voi Astra Pro (mau + depth). Dung:  ./run_astra.sh        (them tham so neu can, vd: --width 640 --height 480)
# Doi camera mau:  CAM=2 ./run_astra.sh
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source "$HOME/br_env/bin/activate" || exit 1
SDK="${BR_SDK:-/home/codientu/Downloads/Orbbec_OpenNI_v2.3.0.86-beta6_linux_release/OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux}"
if [ ! -x ./depth_dump ]; then                    # lan dau: tu bien dich ban doc depth C++
    chmod +x build_depth_dump.sh
    ./build_depth_dump.sh "$SDK" || { echo "Bien dich depth_dump loi"; read -rp "Bam Enter de dong..."; exit 1; }
fi
python run_demo.py --astra --source "${CAM:-0}" --openni-path "$SDK/sdk/libs" "$@"
