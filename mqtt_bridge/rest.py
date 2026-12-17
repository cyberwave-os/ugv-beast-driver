"""Add finite timeouts omitted by SDK 0.7.4 REST calls."""


def bound_rest_requests(client, *, connect_s=2.0, read_s=3.0):
    original = client.api.api_client.call_api

    def call_api(method, url, header_params=None, body=None, post_params=None,
                 _request_timeout=None, **kwargs):
        return original(method, url, header_params, body, post_params,
                        _request_timeout if _request_timeout is not None else (connect_s, read_s), **kwargs)

    client.api.api_client.call_api = call_api
