#!/bin/bash

if [[ $# -eq 0 ]] 
 then
  echo "error, no param"
	exit
fi

aim_hostname="pegasus"
aim_hostip="172.16.1.112"
# aim_hostip="192.168.2.100" #test ip
aim_password="123"
# aim_password="12345678" #test password
aim_dir="/home/pegasus/dw_ros_ws-orin_runtime-docker/docker/integration/install"
aim_delete_cmd="echo $aim_password | sudo -S rm -rf"
origin_dir="$PWD/integration/install"

#aim_hostip test
if ! ping -c 1 $aim_hostip >/dev/null 2>&1 ; then
  echo "can't connect to ip $aim_hostip"
  exit
fi

cp_config=false
cp_planning=false
cp_control=false
cp_prediction=false

#(1) read param
while [ $# -gt 0 ]; do
  case $1 in
    -con)
      cp_config=true
      shift 1;
      ;;
    -pre)
      cp_prediction=true
      shift 1;
      ;;
    -p)
      cp_planning=true
      shift 1;
      ;;
    -c)
      cp_control=true
      shift 1;
      ;;
    -pnc)
      cp_config=true
      cp_planning=true
      cp_control=true
      shift 1;
      ;;
    -ppnc)
      cp_config=true
      cp_planning=true
      cp_control=true
      cp_prediction=true
      shift 1;
      ;;        
    *)
      echo "unknown option: $1"
      exit
      ;;
  esac
done

#(2) check product
if [ $cp_config == true ]; then
    if [ ! -d "$origin_dir/pnc_configs_package" ]; then
      echo "erro, no such dir! $origin_dir/pnc_configs_package" 
      exit
    fi
    aim_delete_cmd="$aim_delete_cmd $aim_dir/pnc_configs_package"
fi

if [ $cp_planning == true ]; then
    if [ ! -d "$origin_dir/planning_package" ]; then
      echo "erro, no such dir! $origin_dir/planning_package" 
      exit
    fi
    aim_delete_cmd="$aim_delete_cmd $aim_dir/planning_package"
fi

if [ $cp_control == true ]; then
    if [ ! -d "$origin_dir/control_package" ]; then
      echo "erro, no such dir! $origin_dir/control_package" 
      exit
    fi
    aim_delete_cmd="$aim_delete_cmd $aim_dir/control_package"
fi

if [ $cp_prediction == true ]; then
    if [ ! -d "$origin_dir/prediction_package" ]; then
      echo "erro, no such dir! $origin_dir/prediction_package" 
      exit
    fi
    aim_delete_cmd="$aim_delete_cmd $aim_dir/prediction_package"
fi

#(3) ssh, delete product ,create aim_dir and exit
expect -c "
spawn ssh $aim_hostname@$aim_hostip $aim_delete_cmd
expect {
   *yes/no* { send \"yes\r\"; exp_continue }
    *password* { send \"$aim_password\r\" }
}
interact
"
sshpass -p $aim_password ssh $aim_hostname@$aim_hostip "mkdir -p $aim_dir"

#(4) scp product
if [ $cp_config == true ]; then
    echo "copy pnc_config_package ------------------------------------------------"
    expect -c "
    spawn scp -r $origin_dir/pnc_configs_package $aim_hostname@$aim_hostip:$aim_dir
    expect {
        *yes/no* { send \"yes\r\"; exp_continue }
        *password* { send \"$aim_password\r\" }
    }
    expect eof"
fi

if [ $cp_control == true ]; then
    echo "copy control_package ------------------------------------------------"
    expect -c "
    spawn scp -r $origin_dir/control_package $aim_hostname@$aim_hostip:$aim_dir
    expect {
        *yes/no* { send \"yes\r\"; exp_continue }
        *password* { send \"$aim_password\r\" }
    }
    expect eof"
fi

if [ $cp_planning == true ]; then
    echo "copy planning_package ------------------------------------------------"
    expect -c "
    spawn scp -r $origin_dir/planning_package $aim_hostname@$aim_hostip:$aim_dir
    expect {
        *yes/no* { send \"yes\r\"; exp_continue }
        *password* { send \"$aim_password\r\" }
    }
    expect eof"
fi

if [ $cp_prediction == true ]; then
    echo "copy prediction_package ------------------------------------------------"
    expect -c "
    spawn scp -r $origin_dir/prediction_package $aim_hostname@$aim_hostip:$aim_dir
    expect {
        *yes/no* { send \"yes\r\"; exp_continue }
        *password* { send \"$aim_password\r\" }
    }
    expect eof"
fi