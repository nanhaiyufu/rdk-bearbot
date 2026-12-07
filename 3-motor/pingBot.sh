seq 1 254 |while read s
do
	ping -c 1 -W 1 192.168.8.$s |grep -v 'stati' |grep -v '^ *$' |grep -v '00% packet loss'
done
