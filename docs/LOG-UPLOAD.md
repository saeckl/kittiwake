# Sending logs

**Send logs…** in the installer app sends the zip of **Save logs…** to the maintainer. The app
encrypts it for a public key in `release.json`. The server stores what it cannot read; the
private key stays on the maintainer's Mac.

## In the app

1. The app makes the zip in a private temporary folder, with the same filter as **Save logs…**.
   Screenshots are optional and are not filtered.
2. It shows what will be sent: the files, the size, the note, the screenshots, the named time and the
   tester ID. The zip can be opened in Finder.
3. **I agree, send now** sends exactly the bytes that were shown, once. Nothing is sent
   without that click, and nothing is repeated by itself.
4. The app shows the server's receipt beside the tester ID and can copy both. It keeps the
   receipts of the last 20 sends in `~/Library/Logs/Kittiwake/sent-logs.json`, and lists them in
   `installer.txt` of later zips.
5. After an error it says what happened and offers to save the same zip on the Desktop.

The address must be HTTPS. Certificates are checked as usual, redirects are refused, and there
is no fallback to HTTP. The request carries no cookies, and its `User-Agent` is `Kittiwake` without
a version.

The app hides **Send logs…** while `log_upload_public_key` is the placeholder or not a key.

## What the server keeps

- **Logs:** 90 days, encrypted; a daily job then deletes them. This holds for uploads from the
  app and from the web page. It does not reach copies the maintainer has fetched before.
- **IP addresses:** one hour, in memory only, for the limit of 6 uploads per hour and address. There is no
  access log with addresses.

## Without internet on the Mac

**Save logs…** in the app, and saving after a failed upload, also write `NAME.kwlog` beside `NAME.zip`.
It is byte for byte what the app would send, in the format below. The web page at
`kittiwake-wifi.de` takes such a file on any device and posts it unchanged. While the key is a
placeholder, no `.kwlog` is written.

## Request

`POST` to `log_upload_url`, `Content-Type: application/octet-stream`, `X-KW-Source: app` (the web
page sends `web`), body 64 bytes to 25 MB
(the app stops at 25,000,000 bytes):

| Offset | Bytes | Content |
|---|---|---|
| 0 | 6 | `KWLOG1` in ASCII |
| 6 | 2 | Length of the encapsulated key, big endian; 32 in this version |
| 8 | 32 | Encapsulated key |
| 40 | rest | Ciphertext of the zip with its 16-byte tag |

The encryption is HPKE (RFC 9180) in base mode, sealed once with sequence number 0:

- KEM: DHKEM(X25519, HKDF-SHA256)
- KDF: HKDF-SHA256
- AEAD: ChaCha20-Poly1305
- `info`: `kittiwake log bundle v1`
- associated data: empty

Another layout gets another first six bytes and another `info`. Base mode does not say who
sent a zip: anyone can encrypt for the public key, so treat every zip as a stranger's file.

## Answers

| Status | Body | In the app |
|---|---|---|
| 201 | `{"receipt":"KWR-XXXX-XXXX"}` | Shows the receipt. |
| 400 | `{"error":…}` | Not accepted. |
| 413 | `{"error":…}` | Too large. |
| 429 | `{"error":…}` | More than 6 in an hour from one address. |
| 507 | `{"error":…}` | No room on the server. |

`GET /v1/health` answers `{"ok":true}`; the app does not use it. The server has no request
that lists, returns or deletes logs.
