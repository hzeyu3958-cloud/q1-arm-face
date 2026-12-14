#!/usr/bin/env python3
"""电脑端：驱动板子上的 bench_ros.py 做扫码识别率测试，用提示音指挥举/放手机。
只用演示码测，不要用真实付款码。

python bench_pc.py --label 20cm_室内 -n 20 --rest 4 --timeout 3

每一轮：低音（放下手机）→ 等 rest 秒 → 两声高音（举起手机）→ 读到或超时结束。
读到：两声短高音；没读到：一声长低音；读错：三声中音。
结果追加到 bench.csv，失败时的相机画面下载到 bench_fail_<label>/。

板子连接信息走环境变量，不要把密码写进代码：
    QR_BOARD_HOST      默认 192.168.128.10
    QR_BOARD_USER      默认 root
    QR_BOARD_PASSWORD  必填
"""
import argparse
import csv
import json
import os
import sys
import time

import paramiko

try:
    import winsound
except ImportError:      # 非 Windows 平台用系统铃声兜底
    winsound = None

HERE = os.path.dirname(os.path.abspath(__file__))
LO, MID, HI = 392, 659, 1046


def beep(freq, dur, n=1, gap=0.12):
    if winsound is None:
        print('\a', end='', flush=True)
        return
    for i in range(n):
        winsound.Beep(freq, dur)
        if i < n - 1:
            time.sleep(gap)


def main():
    sys.stdout.reconfigure(encoding='utf-8', errors='ignore')
    p = argparse.ArgumentParser()
    p.add_argument('--expect', default='DEMO-TICKET:A001')
    p.add_argument('--label', required=True, help='本组条件，如 20cm_室内')
    p.add_argument('-n', type=int, default=20)
    p.add_argument('--rest', type=float, default=4.0, help='两轮之间放下手机的时间')
    p.add_argument('--timeout', type=float, default=3.0)
    p.add_argument('--decoder', default='aruco', choices=['aruco', 'plain'])
    p.add_argument('--board', default=os.environ.get('QR_BOARD_HOST', '192.168.128.10'))
    p.add_argument('--user', default=os.environ.get('QR_BOARD_USER', 'root'))
    a = p.parse_args()
    if not a.expect.startswith('DEMO-'):
        p.error('--expect 须以 DEMO- 开头（失败画面会存盘）')

    password = os.environ.get('QR_BOARD_PASSWORD')
    if not password:
        p.error('请先设置环境变量 QR_BOARD_PASSWORD（板子 SSH 密码）')

    fail_dir = os.path.join(HERE, 'bench_fail_' + a.label)
    os.makedirs(fail_dir, exist_ok=True)

    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(a.board, username=a.user, password=password, timeout=10,
              allow_agent=False, look_for_keys=False)
    sftp = c.open_sftp()
    sftp.put(os.path.join(HERE, 'bench_ros.py'), '/root/bench_ros.py')
    chan = c.get_transport().open_session()
    chan.settimeout(a.timeout + 20)
    chan.exec_command('source /opt/tros/humble/setup.bash && python3 /root/bench_ros.py --decoder %s' % a.decoder)
    out, inp = chan.makefile('r'), chan.makefile_stdin('w')
    first = json.loads(out.readline())
    if 'fatal' in first:
        raise SystemExit('板子未取到画面：%s' % first['fatal'])
    print('相机帧尺寸 %s，解码器 %s' % (first['shape'], a.decoder))

    times, miss, wrong = [], 0, 0
    path = os.path.join(HERE, 'bench_v2.csv')      # 列变了，不和旧 bench.csv 混写
    new_file = not os.path.exists(path)
    with open(path, 'a', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        if new_file:
            wr.writerow(['time', 'label', 'decoder', 'i', 'result', 'sec', 'sharp',
                         'eye', 'frames', 'decodes', 'located', 'first_loc',
                         'fail', 'wrong_text'])
        for i in range(1, a.n + 1):
            beep(LO, 300)
            print('[%d/%d] 放下手机，%d 秒后举起' % (i, a.n, a.rest), flush=True)
            time.sleep(a.rest)
            beep(HI, 150, n=2)
            print('     举手机！', flush=True)
            inp.write('T %s\n' % a.timeout)
            inp.flush()
            r = json.loads(out.readline())
            text = r['text'] or ''
            result = 'ok' if text == a.expect else 'miss' if not text else 'wrong'
            # 误扫到真实付款码时不落盘原文
            shown = text if text.startswith('DEMO-') else '<非演示码 len=%d>' % len(text)
            if result == 'ok':
                times.append(r['sec'])
                beep(HI, 120, n=2)
            elif result == 'miss':
                miss += 1
                beep(LO, 700)
            else:
                wrong += 1
                beep(MID, 200, n=3)
            fail = ''
            if r['fail']:
                fail = '%02d_%s' % (i, r['fail'])
                try:
                    sftp.get('/root/bench_fail/' + r['fail'], os.path.join(fail_dir, fail))
                except OSError:
                    fail = 'download_failed'
            wr.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), a.label, a.decoder, i,
                         result, r['sec'], r['sharp'], r['eye'] or '', r['frames'],
                         r['decodes'], r['located'], r['first_loc'], fail,
                         shown if result == 'wrong' else ''])
            f.flush()
            print('     %s %.2fs 清晰度 %s 眼=%s 取帧=%s 解码次数=%s 定位到=%s%s' % (
                result, r['sec'], r['sharp'], r['eye'] or '-', r['frames'], r['decodes'],
                r['located'], (' 读到=%r' % shown) if result == 'wrong' else ''),
                flush=True)
            time.sleep(1.0)
    inp.write('Q\n')
    inp.flush()
    sftp.close()
    c.close()
    import statistics
    print('%s: 成功 %d/%d，漏读 %d，读错 %d，耗时中位数 %s' % (
        a.label, len(times), a.n, miss, wrong,
        '%.2fs' % statistics.median(times) if times else '-'))


if __name__ == '__main__':
    main()
