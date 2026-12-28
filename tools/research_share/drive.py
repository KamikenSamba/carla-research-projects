"""Publish a snapshot to an approved Google Doc, with no requests for unchanged content."""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

MARKER = "CARLA_DT_RESEARCH_SHARE_V1"
DOCS = "https://docs.googleapis.com/v1/documents/"
DRIVE = "https://www.googleapis.com/drive/v3/files/"
SCOPES = (
    "https://www.googleapis.com/auth/documents",
    "https://www.googleapis.com/auth/drive.metadata.readonly",
)
MAX_BYTES = 128 * 1024


def hash_text(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()


def payload(reports: dict[str, str]) -> str:
    sections = [MARKER, "交通デジタルツイン研究の進捗"]
    sections.extend(f"===== {name} =====\n{text.rstrip()}" for name, text in reports.items())
    return "\n\n".join(sections) + "\n"


def destination_key(config: dict) -> str:
    return hash_text(json.dumps(
        [config["document_id"], config["title"], config["approved_permissions"]], sort_keys=True,
    ))


def make_session(credential_file: str):
    from google.auth.transport.requests import AuthorizedSession
    from google.oauth2 import service_account

    credential_path = Path(credential_file)
    root = Path(__file__).resolve().parents[2]
    if not credential_path.is_absolute() or credential_path.resolve().is_relative_to(root):
        raise ValueError("credential_file はリポジトリ外の絶対パスにしてください")
    try:
        credentials = service_account.Credentials.from_service_account_file(
            str(credential_path), scopes=SCOPES,
        )
    except (OSError, ValueError, TypeError, KeyError) as error:
        raise RuntimeError(f"Google認証鍵を読み取れません ({type(error).__name__})") from None
    return AuthorizedSession(credentials)


def request(session, method: str, url: str, **kwargs) -> dict:
    try:
        response = session.request(method, url, timeout=20, allow_redirects=False, **kwargs)
    except Exception as exc:
        raise RuntimeError(f"Googleへの接続に失敗しました ({type(exc).__name__})") from None
    if response.status_code != 200:
        raise RuntimeError(f"Google API が HTTP {response.status_code} を返しました")
    return response.json()


def check_access(session, config: dict, file_url: str) -> None:
    metadata = request(
        session, "GET", file_url, params={
            "fields": "name,mimeType,trashed,driveId,capabilities(canEdit)",
        },
    )
    if (
        metadata.get("name") != config["title"]
        or metadata.get("mimeType") != "application/vnd.google-apps.document"
        or metadata.get("driveId") or metadata.get("trashed") is not False
        or not metadata.get("capabilities", {}).get("canEdit")
    ):
        raise RuntimeError("同期先の文書名、形式、場所または編集権限が承認時の条件と異なります")

    check_permissions(session, config, file_url)


def check_permissions(session, config, file_url):
    approved = {email.lower(): role for email, role in config["approved_permissions"].items()}
    actual = {}
    params = {
        "fields": "nextPageToken,permissions(type,role,emailAddress,deleted,pendingOwner,view)",
        "includePermissionsForView": "published",
    }
    while True:
        data = request(session, "GET", file_url + "/permissions", params=params)
        for permission in data.get("permissions", []):
            if (permission.get("type") != "user" or not permission.get("emailAddress")
                    or permission.get("deleted") or permission.get("pendingOwner")
                    or permission.get("view") == "published"):
                raise RuntimeError("同期先に未承認の共有設定があります")
            actual[permission["emailAddress"].lower()] = permission["role"]
        if not data.get("nextPageToken"):
            break
        params["pageToken"] = data["nextPageToken"]
    if not actual or actual != approved:
        raise RuntimeError("同期先の共有権限が承認済みの個別アカウントと一致しません")


def get_document(session, doc_url: str) -> tuple[str, str, str, int]:
    data = request(session, "GET", doc_url, params={"includeTabsContent": "true"})
    tabs = data.get("tabs", [])
    if len(tabs) != 1 or tabs[0].get("childTabs"):
        raise RuntimeError("同期専用文書のタブ構成が変わっています")
    tab = tabs[0]
    paragraphs = tab["documentTab"]["body"]["content"]
    text = []
    for block in paragraphs:
        if "sectionBreak" in block:
            continue
        if "paragraph" not in block:
            raise RuntimeError("同期専用文書に本文以外の要素があります")
        for element in block["paragraph"]["elements"]:
            if "textRun" not in element:
                raise RuntimeError("同期専用文書に本文以外の要素があります")
            text.append(element["textRun"]["content"])
    content = "".join(text)
    if not content.startswith(MARKER + "\n"):
        raise RuntimeError("承認済みの同期専用マーカーが見つかりません")
    # Google Docsの最終段落の改行は削除できないため範囲から外す。
    return content, data["revisionId"], tab["tabProperties"]["tabId"], paragraphs[-1]["endIndex"] - 1


def sync(config: dict, content: str, status: dict, save) -> bool:
    doc_id = config["document_id"]
    if not re.fullmatch(r"[a-zA-Z0-9_-]{10,160}", doc_id):
        raise ValueError("document_id が不正です")
    destination = destination_key(config)
    current_hash = hash_text(content)
    same_destination = status.get("destination") == destination
    if same_destination and status.get("synced_hash") == current_hash:
        status["sync_error"] = None
        return False

    if (
        len(content.encode()) > MAX_BYTES
        or re.search(r"[\x00-\x08\x0b-\x1f\ue000-\uf8ff]", content)
    ):
        raise ValueError("同期本文が上限またはGoogle Docsで扱える文字の範囲を超えています")
    doc_url = DOCS + doc_id
    with make_session(config["credential_file"]) as session:
        check_access(session, config, DRIVE + doc_id)
        existing, revision, tab_id, end = get_document(session, doc_url)
        if existing != content:
            known_hashes = {hash_text(MARKER + "\n")}
            if same_destination:
                known_hashes.add(status.get("synced_hash"))
            elif config.get("initial_body_sha256"):
                # To adopt a snapshot seeded outside this installation, require its exact hash.
                known_hashes.add(config["initial_body_sha256"])
            if status.get("attempt_destination") == destination:
                known_hashes.add(status.get("attempt_hash"))
            if hash_text(existing) not in known_hashes:
                raise RuntimeError("同期先の本文に外部変更があります")
            status.update(
                attempt_hash=current_hash, attempt_destination=destination,
                sync_error="同期は開始済みで完了未確認",
            )
            save()
            # 既存の最終改行を使い、同じリビジョンでのみ本文を置換する。
            request(session, "POST", doc_url + ":batchUpdate", json={
                "writeControl": {"requiredRevisionId": revision},
                "requests": [
                    {"deleteContentRange": {"range": {
                        "startIndex": 1, "endIndex": end, "tabId": tab_id,
                    }}},
                    {"insertText": {
                        "location": {"index": 1, "tabId": tab_id}, "text": content[:-1],
                    }},
                ],
            })
            if get_document(session, doc_url)[0] != content:
                raise RuntimeError("Google Docsで同期後の本文が一致しません")
    status.update(
        destination=destination, synced_hash=current_hash,
        sync_error=None, attempt_hash=None, attempt_destination=None,
    )
    return True
