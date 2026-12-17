"""Keep Jupyter's authenticated /files route and make text encoding explicit."""
from pathlib import Path
from jupyter_server.base.handlers import AuthenticatedFileHandler


class Utf8FileHandler(AuthenticatedFileHandler):
    def get_content_type(self):
        if self.absolute_path and Path(self.absolute_path).suffix.lower() in {".md", ".markdown"}:
            return "text/plain; charset=UTF-8"
        value = super().get_content_type()
        if value.startswith("text/") and "charset=" not in value.lower():
            return value + "; charset=UTF-8"
        return value
