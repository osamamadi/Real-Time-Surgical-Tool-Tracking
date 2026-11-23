"""Who am I on Hugging Face, and may I download facebook/sam3 yet?

    python hf_access.py          -> prints the user and the exact access status

Status: approved | pending | not_requested | rejected | error (with the server's own message).
Nothing is downloaded except, when approved, the tiny config.json (that is the proof of access).
"""
import sys

from common import HF_TOKEN, HF_USER, SAM3_REPO


def whoami(token=HF_TOKEN):
    from huggingface_hub import whoami as _whoami
    return _whoami(token=token)["name"]


def classify(message):
    """Map the Hub's refusal text to a status word."""
    m = message.lower()
    if "awaiting" in m or "pending" in m or "being reviewed" in m:
        return "pending"
    if "rejected" in m or "denied" in m:
        return "rejected"
    if "gated" in m or "restricted" in m or "must have access" in m or "403" in m or "401" in m:
        return "not_requested"
    return "error"


def access_status(repo=SAM3_REPO, token=HF_TOKEN):
    """(status, detail). auth_check asks the Hub whether this token may read the repo files."""
    from huggingface_hub import auth_check
    from huggingface_hub.utils import GatedRepoError, HfHubHTTPError, RepositoryNotFoundError
    try:
        auth_check(repo, token=token)
        return "approved", "the token can read the files"
    except GatedRepoError as e:
        return classify(str(e)), str(e).strip().splitlines()[-1]
    except RepositoryNotFoundError as e:
        return "error", "repo not found or token invalid: %s" % str(e).splitlines()[0]
    except HfHubHTTPError as e:
        return classify(str(e)), str(e).strip().splitlines()[0]
    except OSError as e:
        return "error", "network: %s" % e


def main():
    try:
        name = whoami()
    except Exception as e:
        print("[FAIL] token not accepted: %s" % e)
        return 2
    print("whoami: %s %s" % (name, "(OK)" if name == HF_USER else "(EXPECTED %s!)" % HF_USER))
    status, detail = access_status()
    print("%s: %s" % (SAM3_REPO, status.upper()))
    print("  hub says: %s" % detail)
    return 0 if status == "approved" else 1


if __name__ == "__main__":
    sys.exit(main())
