"""阿里云服务地址与 HTTP 跳转约束。"""

import os
import re
import socket
from http.client import HTTPSConnection
from urllib.request import HTTPRedirectHandler, HTTPSHandler, ProxyHandler, build_opener


def dashscope_host(workspace: str = "") -> str:
    if not workspace:
        return "dashscope.aliyuncs.com"
    if not re.fullmatch(r"[a-zA-Z0-9-]+", workspace):
        raise ValueError("DASHSCOPE_WORKSPACE_ID 格式无效")
    return f"{workspace}.cn-beijing.maas.aliyuncs.com"


def connect_ipv4(address, timeout, source_address=None):
    host, port = address
    ipv4 = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_STREAM)[0][4]
    return socket.create_connection(ipv4, timeout, source_address)


class AliyunHTTPSConnection(HTTPSConnection):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._create_connection = connect_ipv4


class AliyunHTTPSHandler(HTTPSHandler):
    def https_open(self, req):
        return self.do_open(AliyunHTTPSConnection, req, context=self._context)


class NoCloudRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def _build_opener():
    """默认沿用系统代理；只有显式设 LAMP_DIRECT=1 才强制绕开代理。

    校园网或代理软件把阿里云握手搞坏时（表现为 SSL 报错、连接被重置），
    设这个环境变量能直接绕过去。默认关闭，避免改掉别人的网络环境。
    """
    handlers = [AliyunHTTPSHandler(), NoCloudRedirect()]
    if os.environ.get("LAMP_DIRECT") == "1":
        handlers.insert(0, ProxyHandler({}))
    return build_opener(*handlers)


# 阿里云端点直连 IPv4，TLS 仍按原域名校验证书。
cloud_open = _build_opener().open
