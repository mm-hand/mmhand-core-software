"""连接失败的只读诊断分类。

职责：将传输观测转成连接失败原因，不执行恢复动作。
线程：应用操作线程调用，无后台线程。
输入：当前连接的字节数、帧数、协议状态及错误。
输出：可读的故障说明。
状态所有权：不持有连接或设备状态。
禁止依赖：禁止依赖 UI、硬件控制、设备复位及文件写入。
"""


def describe_connection_failure(diag):
    port = str(diag.get('port', 'P4'))
    if diag.get('error'):
        return f'{port}: serial transport failed: {diag["error"]}'
    if diag.get('handshake_rejected'):
        selected = diag['selected_hand'].title()
        device = diag.get('device_hand')
        if device and device != diag['selected_hand']:
            return f'{port}: selected {selected}, but P4 is bound to {device.title()}. Check the physical hand before switching.'
        status = diag.get('hello_status')
        if status:
            return f'{port}: P4 rejected the {selected} handshake (HELLO status={status}). Check the hand and firmware.'
        return f'{port}: the P4 fingerprint does not match the {selected} protocol contract. Check the hand and firmware.'
    if not diag.get('rx_bytes', 0):
        return f'{port}: USB opened, but P4 sent no bytes within 10 seconds.'
    if not diag.get('rx_packets', 0):
        return f'{port}: received {diag["rx_bytes"]} bytes, but no valid P4 protocol frames.'
    if not diag.get('protocol_compatible', False):
        return f'{port}: protocol frames received, but the protocol handshake was not accepted. Check the selected hand, P4 firmware and device identity.'
    return f'{port}: protocol handshake succeeded, but no fresh system status arrived within 10 seconds.'
