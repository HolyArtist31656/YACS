// Copyright (c) 2026 Yet Another Software Suite / YACSim Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yacsim.core.cad;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class GlbHeaderValidatorTest {
  private static final int VERSION_OFFSET = 4;
  private static final int LENGTH_OFFSET = 8;
  private static final int CHUNK_LENGTH_OFFSET = 12;
  private static final int CHUNK_TYPE_OFFSET = 16;

  private final GlbHeaderValidator validator = new GlbHeaderValidator();

  /** A 24-byte GLB: 12-byte header, 8-byte chunk header and the JSON "{}" padded to 4 bytes. */
  private static byte[] minimalGlb() {
    ByteBuffer glb = ByteBuffer.allocate(24).order(ByteOrder.LITTLE_ENDIAN);
    glb.putInt(0x46546C67).putInt(2).putInt(24);
    glb.putInt(4).putInt(0x4E4F534A);
    glb.put("{}  ".getBytes(StandardCharsets.US_ASCII));
    return glb.array();
  }

  private static byte[] withInt(byte[] glb, int offset, int value) {
    ByteBuffer.wrap(glb).order(ByteOrder.LITTLE_ENDIAN).putInt(offset, value);
    return glb;
  }

  private void assertRejected(byte[] glb, String expectedReason) {
    CadMeshValidationException error =
        assertThrows(CadMeshValidationException.class, () -> validator.validate(glb));
    assertTrue(error.getMessage().contains(expectedReason), error.getMessage());
  }

  @Test
  @DisplayName("Accepts a valid minimal GLB 2.0 byte array")
  void acceptsValidMinimalGlb() {
    assertEquals(new GlbHeaderValidator.GlbHeader(24, 4), validator.validate(minimalGlb()));
  }

  @Test
  @DisplayName("Accepts a valid minimal GLB 2.0 file")
  void acceptsValidMinimalGlbFile(@TempDir Path dir) throws IOException {
    Path file = Files.write(dir.resolve("minimal.glb"), minimalGlb());

    assertEquals(new GlbHeaderValidator.GlbHeader(24, 4), validator.validate(file));
  }

  @Test
  @DisplayName("Rejects bad magic bytes")
  void rejectsBadMagicBytes() {
    byte[] glb = minimalGlb();
    glb[0] = 'X';

    assertRejected(glb, "bad magic bytes");
  }

  @Test
  @DisplayName("Rejects an unsupported GLB version")
  void rejectsUnsupportedVersion() {
    assertRejected(withInt(minimalGlb(), VERSION_OFFSET, 1), "unsupported GLB version 1");
  }

  @Test
  @DisplayName("Rejects a truncated payload whose declared length does not match")
  void rejectsTruncatedLengthMismatch() {
    assertRejected(Arrays.copyOf(minimalGlb(), 22), "declared length 24 but actual length is 22");
  }

  @Test
  @DisplayName("Rejects trailing bytes beyond the declared length")
  void rejectsTrailingBytes() {
    assertRejected(Arrays.copyOf(minimalGlb(), 28), "declared length 24 but actual length is 28");
  }

  @Test
  @DisplayName("Rejects input shorter than the 12-byte header")
  void rejectsShortHeader() {
    assertRejected(Arrays.copyOf(minimalGlb(), 11), "shorter than the 12-byte GLB header");
    assertRejected(new byte[0], "shorter than the 12-byte GLB header");
  }

  @Test
  @DisplayName("Rejects a header-only GLB with a missing JSON chunk")
  void rejectsMissingJsonChunk() {
    byte[] headerOnly = withInt(Arrays.copyOf(minimalGlb(), 12), LENGTH_OFFSET, 12);

    assertRejected(headerOnly, "missing JSON chunk header");
  }

  @Test
  @DisplayName("Rejects a GLB whose first chunk is BIN instead of JSON")
  void rejectsNonJsonFirstChunk() {
    assertRejected(withInt(minimalGlb(), CHUNK_TYPE_OFFSET, 0x004E4942), "first chunk is not JSON");
  }

  @Test
  @DisplayName("Rejects a JSON chunk length that is empty, too long or unsigned overflow")
  void rejectsJsonChunkOutOfBounds() {
    assertRejected(withInt(minimalGlb(), CHUNK_LENGTH_OFFSET, 0), "empty or out of bounds");
    assertRejected(withInt(minimalGlb(), CHUNK_LENGTH_OFFSET, 8), "empty or out of bounds");
    assertRejected(withInt(minimalGlb(), CHUNK_LENGTH_OFFSET, -1), "empty or out of bounds");
  }

  @Test
  @DisplayName("Rejects a JSON chunk length that is not 4-byte aligned")
  void rejectsUnalignedJsonChunk() {
    assertRejected(withInt(minimalGlb(), CHUNK_LENGTH_OFFSET, 2), "not a multiple of 4");
  }

  @Test
  @DisplayName("Rejects an oversized byte array and accepts one exactly at the limit")
  void rejectsOversizedPayload() {
    GlbHeaderValidator tooSmall = new GlbHeaderValidator(23);

    CadMeshValidationException error =
        assertThrows(CadMeshValidationException.class, () -> tooSmall.validate(minimalGlb()));

    assertTrue(error.getMessage().contains("exceeds the limit of 23"), error.getMessage());
    assertEquals(24, new GlbHeaderValidator(24).validate(minimalGlb()).totalLengthBytes());
  }

  @Test
  @DisplayName("Rejects an oversized file")
  void rejectsOversizedFile(@TempDir Path dir) throws IOException {
    Path file = Files.write(dir.resolve("large.glb"), minimalGlb());
    GlbHeaderValidator tooSmall = new GlbHeaderValidator(23);

    CadMeshValidationException error =
        assertThrows(CadMeshValidationException.class, () -> tooSmall.validate(file));

    assertTrue(error.getMessage().contains("exceeds the limit of 23"), error.getMessage());
  }

  @Test
  @DisplayName("Rejects a missing file")
  void rejectsMissingFile(@TempDir Path dir) {
    assertThrows(
        CadMeshValidationException.class, () -> validator.validate(dir.resolve("absent.glb")));
  }

  @Test
  @DisplayName("Rejects a size limit that is not positive")
  void rejectsNonPositiveSizeLimit() {
    assertThrows(IllegalArgumentException.class, () -> new GlbHeaderValidator(0));
  }
}
