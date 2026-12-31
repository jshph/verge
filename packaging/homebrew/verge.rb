class Verge < Formula
  desc "Fast G-code safety linter, slicer post-processor, and toolpath compiler"
  homepage "https://github.com/jshph/verge"
  version "0.2.0"
  license "MIT"

  on_macos do
    on_arm do
      url "https://github.com/jshph/verge/releases/download/v0.2.0/verge-v0.2.0-aarch64-apple-darwin.tar.gz"
      sha256 "bfafce42859c3af19964fba781e332683610a3a9bc8f5398243149116509533d"
    end

    on_intel do
      url "https://github.com/jshph/verge/releases/download/v0.2.0/verge-v0.2.0-x86_64-apple-darwin.tar.gz"
      sha256 "1f4dd88665c1d094dfa9255dce88dba4586b1ff8a8dc0e874aa9bd46b3ba4919"
    end
  end

  on_linux do
    on_arm do
      url "https://github.com/jshph/verge/releases/download/v0.2.0/verge-v0.2.0-aarch64-unknown-linux-gnu.tar.gz"
      sha256 "f2969f02779fac416caa22a4be856c8adb4500662103810369642de2574bc183"
    end

    on_intel do
      url "https://github.com/jshph/verge/releases/download/v0.2.0/verge-v0.2.0-x86_64-unknown-linux-gnu.tar.gz"
      sha256 "6087b661d5501364d3bc5e95f18a4ad4cc94ee66ec62329960f53513f5634523"
    end
  end

  def install
    bin.install "verge"
  end

  test do
    assert_match version.to_s, shell_output("#{bin}/verge --version")
  end
end
