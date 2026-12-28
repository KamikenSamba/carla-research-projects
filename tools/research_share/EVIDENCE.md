# 交通DTのレビュー用証跡

従来の record / record-run と5分タスクを使う。追加設定がない環境では索引を作らない。
非公開の config.json の registry に次の review_index を追加する。例のID、ハッシュは架空。
各試行の research-run.json を先に検証し、そのファイル自体の SHA-256 を指定する。
既存の試行原本を編集しない。時刻はJST。実機前の fingerprint の head（commit）、fingerprint、
dirty を code.kind=worktree に記録する。未取得は未確認。files 形式はファイル別ハッシュと
名前順の compact JSON の SHA-256 を併記し、作業ツリー指紋と区別する。

```json
{
  "review_index": {
    "runs": [{
      "run_id": "example",
      "manifest_sha256": "<64 hex>",
      "mode": "OFFLINE",
      "map": "UNKNOWN",
      "version": "UNKNOWN",
      "seed": null,
      "links": {
        "summary.csv": {
          "medium": "github",
          "commit": "<40 hex>",
          "path": "review_data/summary.csv",
          "approved_sha256": "<64 hex>"
        }
      }
    }]
  }
}
```

- mode は OFFLINE または CARLA。設定と元証跡の対応は登録時に人が確認する。
  元のrunにdirtyがない場合だけ、証明できれば各試行にdirty真偽値を追加する。
  結果のPASSは実機区分や第三者の検証を意味しない。
- links は登録相対パスから公開済みの固定参照への対応。未指定ならローカルのみ。
  GitHubは公開リポジトリ。本人承認済みの軽量データのみ。1ファイル1 MiBまで。
  CSV/JSONは本人確認後の承認ハッシュが必須。gitignoreは変更しない。
  公開ブランチ履歴に含まれローカルでも検証できたcommitのGit blobと原本のバイト数・SHA-256を比較する。
  改行変換を含む不一致、未push、参照不能はリンクを出さない。
  実行に用いたとは限らない参考資料は各試行の references 配列に path, commit, bytes, sha256 を指定する。
  設定JSONも approved_sha256 を付ける。実験ID、ファイル名、条件に機密・個人情報を入れない。
- 大容量は原本を残し、承認前にフォルダID、全権限、対象別サイズと合計上限を提示する。
  本ツールはアップロード・共有設定変更・Git書込を行わない。別途承認後の既存Driveファイルに限り
  review_index.drive に folder, approved_permissions（個人と役割の対応）, credential_file
  （リポジトリ外）, max_bytes（1件上限）を設定。links は medium=drive, file_id, approved_sha256。
  既存台帳のサイズ上限を超える原本は各試行の large_files に相対パスとSHA-256の対応を追加可能。
  親とファイルの両方の非公開ACL、直接の親、サイズ、Drive提供のSHA-256を読み取り専用で確認する。
  共有ドライブやハッシュ取得不能の対象は未確認。鍵や権限一覧を索引に載せない。
- progress.py refresh 後、state/review-index.json と state/drive-preview.txt を点検する。
  入力破損や二重登録では送信を止める。旧索引は前回分として扱い、最新とはみなさない。
  既存の本文容量上限を維持する。承認後の run / verify で文書を読み戻す。
  ChatGPT・Museの取得は別確認。各試行の readbacks 配列に reader, path, uri, sha256（期待値）,
  at（オフセット付き日時）, status（MATCH / MISMATCH / DENIED）を独立確認の記録に基づいて登録する。
  MATCHは実ファイルを取得して照合した場合だけ。未記録はUNKNOWN。
- オフラインテストは python -m unittest discover -s tools/research_share で実行する。
