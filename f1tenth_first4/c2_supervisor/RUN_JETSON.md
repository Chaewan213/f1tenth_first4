# GAP 원본 명령 직접 전달 시험판

GAP에서는 Jetson의 원본 Fast Disparity v4가 계산한 속도·조향을 C-2가 차량 mux로 전달합니다. GAP 경로에는 팀 AEB 필터가 없습니다. LANE은 카메라 주행 명령을 팀 AEB 필터를 거쳐 전달하며 목표 속도 상한은 1.0 m/s입니다. AUTO는 GAP으로 시작해 양방향 전환을 반복합니다. RB를 놓거나 선택된 명령이 만료되면 정지합니다.

Windows PowerShell에서 ZIP을 전송합니다.

```powershell
$z = Get-ChildItem "$env:USERPROFILE\Downloads" -File -Filter "c2_gap_direct_1ms*.zip" | Sort-Object LastWriteTime -Descending | Select-Object -First 1
if ($z) { scp "$($z.FullName)" hyu@172.16.64.131:/tmp/c2-gap-direct.zip } else { Write-Host "Downloads에서 ZIP을 찾지 못했습니다." }
```

Jetson SSH에서 설치합니다. 차량 bringup과 카메라를 켜고, 다른 주행 프로그램을 종료한 뒤 점검과 주행을 순서대로 실행합니다.

```bash
python3 /tmp/c2-gap-direct.zip
bash ~/c2_gap_direct_1ms/run_c2.sh --drive --mode AUTO --preflight-only
bash ~/c2_gap_direct_1ms/run_c2.sh --drive --mode AUTO
```

GAP 고정으로 확인할 때는 `--mode GAP`을 사용합니다. CSV의 `forwarded_v4_to_mux`와 `forwarded_camera_through_aeb`는 해당 명령 경로를 표시합니다. Jetson의 원본 주행 파일은 수정하지 않습니다.
