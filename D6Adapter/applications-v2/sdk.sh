for cfg in "$@";do
    ck=''
    if [[ $cfg == checked ]];then ck="$A/build/d6-param-step14-20261221-01/checked/input/physx/bin/linux.x86_64/checked";fi
    rc=0
    SDK_JOBS=6 LOCAL_CHECKED="$ck" bash acceptance-v2/sdk/run.sh "$R/sdk-$cfg" "$W/sdk-$cfg" >"$R/sdk-$cfg.log" 2>&1 || rc=$?
    echo "$cfg $rc"
    tail -3 "$R/sdk-$cfg.log"
    tail -10 "$R/sdk-$cfg/ctest.log" || tail -6 "$R/sdk-$cfg/configure.log"
done
