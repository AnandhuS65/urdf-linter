"""Safe storage of files that were dropped into the dashboard.

Every upload goes into its own folder inside one temporary folder.  File
names come from the browser, so they are treated as untrusted: a name such
as "../../.bashrc" must never be written outside the upload folder.
"""

# os is used for file paths
import os
# zipfile reads dropped zip archives
import zipfile

# The most data one upload session may hold (bytes): 300 MB
MAX_SESSION_BYTES = 300 * 1024 * 1024
# The most files one upload session may hold
MAX_SESSION_FILES = 5000
# Data is copied in pieces of this size (bytes)
CHUNK = 1024 * 1024


class UploadError(Exception):
    """Raised when an upload is refused."""


def safe_join(folder, relative_path):
    """Join folder and relative_path, refusing paths that leave the folder."""
    # Browsers on Windows may send backslashes
    relative_path = relative_path.replace("\\", "/")
    # Split into parts and drop empty parts and "."
    parts = [part for part in relative_path.split("/") if part not in ("", ".")]
    # ".." would climb out of the folder, an empty name is no file at all
    if not parts or ".." in parts:
        raise UploadError(f"file name not allowed: {relative_path!r}")
    # Build the full path and resolve it
    target = os.path.realpath(os.path.join(folder, *parts))
    root = os.path.realpath(folder)
    # Final safety net: the result must still be inside the folder
    if not target.startswith(root + os.sep):
        raise UploadError(f"file name not allowed: {relative_path!r}")
    return target


def folder_usage(folder):
    """Return (number of files, total bytes) stored in a folder."""
    count = 0
    size = 0
    for directory, _, names in os.walk(folder):
        for name in names:
            count += 1
            size += os.path.getsize(os.path.join(directory, name))
    return count, size


def save_stream(folder, relative_path, stream, length):
    """Write "length" bytes from a stream into the folder.  Returns the path."""
    # Check the limits before writing anything
    count, size = folder_usage(folder)
    if count + 1 > MAX_SESSION_FILES:
        raise UploadError(f"too many files (limit {MAX_SESSION_FILES})")
    if size + length > MAX_SESSION_BYTES:
        raise UploadError(f"upload too large (limit {MAX_SESSION_BYTES // (1024 * 1024)} MB)")
    # Find a safe place and create its folder
    target = safe_join(folder, relative_path)
    os.makedirs(os.path.dirname(target), exist_ok=True)
    # Copy the data piece by piece, so a big file does not fill the memory
    remaining = length
    with open(target, "wb") as handle:
        while remaining > 0:
            piece = stream.read(min(CHUNK, remaining))
            # The browser closed the connection early
            if not piece:
                raise UploadError("upload was cut off")
            handle.write(piece)
            remaining -= len(piece)
    return target


def extract_zip(zip_path, folder):
    """Unpack a zip archive into the folder, with the same safety rules."""
    try:
        archive = zipfile.ZipFile(zip_path)
    except zipfile.BadZipFile as error:
        raise UploadError(f"not a valid zip file: {error}") from error
    with archive:
        # Real files only (no folders)
        entries = [entry for entry in archive.infolist() if not entry.is_dir()]
        # Check the limits with the sizes the archive announces
        count, size = folder_usage(folder)
        if count + len(entries) > MAX_SESSION_FILES:
            raise UploadError(f"too many files in the zip (limit {MAX_SESSION_FILES})")
        if size + sum(entry.file_size for entry in entries) > MAX_SESSION_BYTES:
            raise UploadError(f"zip too large when unpacked (limit {MAX_SESSION_BYTES // (1024 * 1024)} MB)")
        for entry in entries:
            # The same name check as for single files
            target = safe_join(folder, entry.filename)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            # Copy at most the announced size: a "zip bomb" lies about it
            remaining = entry.file_size
            with archive.open(entry) as source, open(target, "wb") as handle:
                while True:
                    piece = source.read(CHUNK)
                    if not piece:
                        break
                    remaining -= len(piece)
                    if remaining < 0:
                        raise UploadError("zip entry is larger than it claims")
                    handle.write(piece)
    # The archive itself is no longer needed
    os.remove(zip_path)
