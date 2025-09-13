// adat_rx_2_eth_raw.c
// Raspberry PICO 2, RP2350
// Auteur : jeanmarc.villers@wanadoo.fr
// Licence Creative Commons CC BY-NC-SA
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/pwm.h"
#include "pico/multicore.h"
#include "Routines_W5500.h"
#include "adat_rx_rp2040_pio0_sm0.pio.h"

// MAC source
#define MAC_src_pF 0x00
#define MAC_src_2  0x00
#define MAC_src_3  0x00
#define MAC_src_4  0x06
#define MAC_src_5  0x05
#define MAC_src_pf 0x94

// MAC destination. Tous les recepteurs ont cette MAC en MAC source.
#define MAC_dest_pF 0x00
#define MAC_dest_2  0x00
#define MAC_dest_3  0x00
#define MAC_dest_4  0x01
#define MAC_dest_5  0x07
#define MAC_dest_pf 0x15

// Macros pour la LED d'etat du systeme
#define D1_VERTE gpio_put_masked(0x00000C00, 0x00000800)
#define D1_ROUGE gpio_put_masked(0x00000C00, 0x00000400)
#define D1_OFF gpio_put_masked(0x00000C00, 0x00000000)

uint32_t i;
uint8_t buffer_4_adat[768]; // 2 * 16 trames ADAT de 24 octets (192 bits) chacune
                            // Buffer rempli par les canaux DMA depuis la machine
                            // PIO de reception ADAT. 
volatile uint16_t ind_lect_adat_4_buffer;

uint32_t dma_chan_4_adat_1, dma_chan_4_adat_2;
volatile bool flag_it;
uint16_t ind_buffer_tx_W5500;
uint8_t buffer_tx_W5500[512], buffer_rx_W5500[512];

uint16_t PTR_S0_TX_WR;
uint64_t t_debut_wd_lien_adat;

// Code pour le core 1.
// Mise a rouge de la LED d'etat du systeme si pas de reception ADAT
// depuis 1 ms.
void core1_entry()
{
    while (1)
      {
        if ((time_us_64() - t_debut_wd_lien_adat) > 1000)
        D1_ROUGE;
      }
} 

// Interruption declenchee a chaque fin de transfert d'un canal DMA.
void dma_handler() {
    if (!flag_it)
        {
            // IT pour fin de transfert avec le DMA 1 qui remplit la partie
            // basse du buffer buffer_4_adat.
            flag_it = true;
            // Reinitialisation de la source d'IT.
            dma_hw->ints0 = 1u << dma_chan_4_adat_1;
            // Reinitialisation du pointeur a la base de la partie basse du buffer
            // pour le prochain transfert par DMA1.
            dma_channel_set_write_addr(dma_chan_4_adat_1, &buffer_4_adat[0], false);            
            ind_lect_adat_4_buffer = 0; // indice a partir duquel le buffer sera lu
                                        // pour envoi sur Ethernet
        }
    else
        {
            // IT pour fin de transfert avec le DMA 2
            // Memes commentaires que ci-dessus.
            flag_it = false;
            dma_hw->ints0 = 1u << dma_chan_4_adat_2;
            dma_channel_set_write_addr(dma_chan_4_adat_2, &buffer_4_adat[384], false);
            ind_lect_adat_4_buffer = 384; 
        }              
}

int main() {

    // LED integree au PICO 2 utilisee pour DEBUG 
    const uint LED_PIN = PICO_DEFAULT_LED_PIN;
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);

    // LED D1 Etats systeme
    gpio_init(10);
    gpio_set_dir(10, GPIO_OUT);
    gpio_init(11);
    gpio_set_dir(11, GPIO_OUT);
    D1_ROUGE;

// Installation de deux canaux DMA chaines qui transportent a tour de role
// les donnees ADAT en provenance de la machine PIO.
    flag_it = false;
    ind_lect_adat_4_buffer = 0;
    dma_chan_4_adat_1 = dma_claim_unused_channel(true);
    dma_chan_4_adat_2 = dma_claim_unused_channel(true);    
    // DMA 1, envoi de la parie basse du buffer.
    dma_channel_config c1 = dma_channel_get_default_config(dma_chan_4_adat_1);
    channel_config_set_transfer_data_size(&c1, DMA_SIZE_32);
    channel_config_set_read_increment(&c1, false);
    channel_config_set_write_increment(&c1, true);
    channel_config_set_chain_to(&c1, dma_chan_4_adat_2);
    channel_config_set_dreq(&c1, DREQ_PIO0_RX0);
    dma_channel_set_irq0_enabled(dma_chan_4_adat_1, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_configure(
        dma_chan_4_adat_1,
        &c1,
        &buffer_4_adat[0], // A ecrire a la base du buffer,
        &pio0_hw->rxf[0],  // Reception sur la FIFO de la machine PIO
        96,                // 48 mots de 4 octets a transferer
        false              // Ne pas demarrer maintenant.
    );

    // DMA 2, envoi de la parie haute du buffer.
    dma_channel_config c2 = dma_channel_get_default_config(dma_chan_4_adat_2);
    channel_config_set_transfer_data_size(&c2, DMA_SIZE_32);
    channel_config_set_read_increment(&c2, false);
    channel_config_set_write_increment(&c2, true);
    channel_config_set_chain_to(&c2, dma_chan_4_adat_1);
    channel_config_set_dreq(&c2, DREQ_PIO0_RX0);
    dma_channel_set_irq0_enabled(dma_chan_4_adat_2, true);

    dma_channel_configure(
        dma_chan_4_adat_2,
        &c2,
        &buffer_4_adat[384], // A ecrire dans la seconde partie du buffer,
        &pio0_hw->rxf[0],
        96,
        false             
    );

    // PIO 0, machine 0 
    uint offset_pio0_sm0 = pio_add_program(pio0, &adat_rx_rp2040_pio0_sm1_program);
    uint sm_pio0_sm0 = pio_claim_unused_sm(pio0, true);
    adat_rx_rp2040_pio0_sm1_program_init(pio0, sm_pio0_sm0, offset_pio0_sm0);

    memset(buffer_4_adat, 0x00, sizeof (buffer_4_adat));

    pio_sm_set_enabled(pio0, sm_pio0_sm0, true);
    
    gpio_put(LED_PIN, 1);
    sleep_ms(500);

    // Installation du SPI1 a 50 MHz pour le W5500 U10 du schema.
    spi_init(spi1, 50000000);
    gpio_set_function(28, GPIO_FUNC_SPI); // MISO
    gpio_set_function(26, GPIO_FUNC_SPI); // SCLK
    gpio_set_function(27, GPIO_FUNC_SPI); // MOSI
    
    // Installation du SPI0 a 50 MHz pour le W5500 U1 du schema.
    spi_init(spi0, 50000000);
    gpio_set_function(16, GPIO_FUNC_SPI); // MISO
    gpio_set_function(18, GPIO_FUNC_SPI); // SCLK
    gpio_set_function(19, GPIO_FUNC_SPI); // MOSI

    gpio_init(22); // /CS du W5500 U1
    gpio_set_dir(22, GPIO_OUT);
    gpio_put(22, 1);    

    gpio_init(21); // /RESET du W5500 U1
    gpio_set_dir(21, GPIO_OUT);
    gpio_put(21, 1);
    sleep_ms(100);
    gpio_put(21, 0);
    sleep_ms(10);
    gpio_put(21, 1);
    sleep_ms(100);

    gpio_init(17); // /CS du W5500 U10
    gpio_set_dir(17, GPIO_OUT);
    gpio_put(17, 1);    

    gpio_init(20); // /RESET du W5500 U10
    gpio_set_dir(20, GPIO_OUT);
    gpio_put(20, 1);
    sleep_ms(100);
    gpio_put(20, 0);
    sleep_ms(10);
    gpio_put(20, 1);
    sleep_ms(100);

    // Configuration du W5500 U10 - Utilise en emission uniquement.
    // Configuration de la socket 0 - MAC RAW avec filtrage
    W5500_ecrt_Sn_MR(spi1, 22, 0, 0x84);
    W5500_ecrt_Sn_RXBUF_SIZE(spi1, 22, 0, 1);
    W5500_ecrt_Sn_TXBUF_SIZE(spi1, 22, 0, 16);
    W5500_ecrt_Sn_DEST_MAC(spi1, 22, 0, MAC_dest_pF, MAC_dest_2, MAC_dest_3, MAC_dest_4, MAC_dest_5, MAC_dest_pf);
    W5500_ecrt_Sn_CR(spi1, 22, 0, 0x01);// Ouverture de la socket 0

    // Configuration du W5500 U1 - Utilise en emission uniquement.
    // Configuration de la socket 0 - MAC RAW avec filtrage
    W5500_ecrt_Sn_MR(spi0, 17, 0, 0x84);
    W5500_ecrt_Sn_RXBUF_SIZE(spi0, 17, 0, 1);
    W5500_ecrt_Sn_TXBUF_SIZE(spi0, 17, 0, 16);
    W5500_ecrt_Sn_DEST_MAC(spi0, 17, 0, MAC_dest_pF, MAC_dest_2, MAC_dest_3, MAC_dest_4, MAC_dest_5, MAC_dest_pf);
    W5500_ecrt_Sn_CR(spi0, 17, 0, 0x01);// Ouverture de la socket 0

    multicore_launch_core1(core1_entry);

    // Lancement des transferts DMA.
    dma_start_channel_mask(1u << dma_chan_4_adat_1);
    
    for(i=0; i<1; i++) // Deblocage de la machine PIO en lui envoyant
        {              // le nombre de quartet (-1) a recevoir au sein de
                       // chaque trame ADAT.
            pio_sm_put_blocking(pio0, sm_pio0_sm0, 47);
        }

    ind_buffer_tx_W5500 = 15;   // Les 15 premiers octes sont utilises
                                // pour le protocole de bas niveau d'un W5500.
    PTR_S0_TX_WR = 0x0000;
    for(;;) // boucle principale
        {           
            // Attente de remplissage d'une moitie (basse / haute) du buffer
            // buffer_4_adat
            while ((flag_it && ind_lect_adat_4_buffer == 384)
                    || ((!flag_it) && ind_lect_adat_4_buffer == 768))
                        {
                            gpio_put(LED_PIN, gpio_get(LED_PIN)==1?0:1);                            
                        }
            t_debut_wd_lien_adat = time_us_64();   
            D1_VERTE;
            
            // pf à pF sur buffer_tx_W5500
            // Voir mapping_fifo.png pour les indices de buffer_4_adat
            // selon le remplissage de la FIFO par la machine PIO.

            // Canal 1
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            // Canal 2
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer];
            // Canal 3
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            // Canal 4
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            // Canal 5
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            // Canal 6
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            // Canal 7
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            // Canal 8
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+22];

            ind_lect_adat_4_buffer+=24;
       
            // pf à pF
            // Canal 1
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            // Canal 2
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer];
            // Canal 3
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            // Canal 4
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            // Canal 5
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            // Canal 6
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            // Canal 7
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            // Canal 8
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            buffer_tx_W5500[ind_buffer_tx_W5500++] = buffer_4_adat[ind_lect_adat_4_buffer+22];
       
            ind_lect_adat_4_buffer+=24;

            if (ind_buffer_tx_W5500 == 399) // 399 = 15 + 24 * 16, car on s'apprete a envoyer 16 trames ADAT
                {   
                    buffer_tx_W5500[0] = PTR_S0_TX_WR>>8; // Ecriture d'un groupe de 12 octets audio sur la FIFO d'emission du W5500.
                    buffer_tx_W5500[1] = PTR_S0_TX_WR;
                    buffer_tx_W5500[2] = 0x14;

                    // MAC dest
                    buffer_tx_W5500[3] = MAC_dest_pF;
                    buffer_tx_W5500[4] = MAC_dest_2;
                    buffer_tx_W5500[5] = MAC_dest_3;
                    buffer_tx_W5500[6] = MAC_dest_4;
                    buffer_tx_W5500[7] = MAC_dest_5;
                    buffer_tx_W5500[8] = MAC_dest_pf;
                   
                    // MAC src
                    buffer_tx_W5500[9] = MAC_src_pF;
                    buffer_tx_W5500[10] = MAC_src_2;
                    buffer_tx_W5500[11] = MAC_src_3;
                    buffer_tx_W5500[12] = MAC_src_4;
                    buffer_tx_W5500[13] = MAC_src_5;
                    buffer_tx_W5500[14] = MAC_src_pf;       
  
                    // Envoi sur la FIFO d'emission du W5500 U10
                    gpio_put(22, 0);
                    spi_write_read_blocking(spi1, buffer_tx_W5500, buffer_rx_W5500, 399);
                    gpio_put(22, 1);

                    // Envoi sur la FIFO d'emission du W5500 U1
                    gpio_put(17, 0);
                    spi_write_read_blocking(spi0, buffer_tx_W5500, buffer_rx_W5500, 399);        
                    gpio_put(17, 1);  
                    
                    // Mise a jour des pointeurs d'emission des W5500 PTR_S0_TX_WR
                    PTR_S0_TX_WR+=396; // 384 octets de donnees audio + 12 octets d'adresses MAC.                     

                    buffer_tx_W5500[0] = 0x00;
                    buffer_tx_W5500[1] = 0x24;
                    buffer_tx_W5500[2] = 0x0C;
                    buffer_tx_W5500[3] = PTR_S0_TX_WR>>8;
                    buffer_tx_W5500[4] = PTR_S0_TX_WR;
                    gpio_put(22, 0);                    
                    spi_write_read_blocking(spi1, buffer_tx_W5500, buffer_rx_W5500, 5); 
                    gpio_put(22, 1);                   
                    
                    gpio_put(17, 0);
                    spi_write_read_blocking(spi0, buffer_tx_W5500, buffer_rx_W5500, 5);
                    gpio_put(17, 1);

                    // Validation des emissions sur les W5500 dans S0_CR.
                    buffer_tx_W5500[0] = 0x00;
                    buffer_tx_W5500[1] = 0x01;
                    buffer_tx_W5500[2] = 0x0C;
                    buffer_tx_W5500[3] = 0x20;
                    gpio_put(22, 0);
                    spi_write_read_blocking(spi1, buffer_tx_W5500, buffer_rx_W5500, 4);
                    gpio_put(22, 1);

                    gpio_put(17, 0);
                    spi_write_read_blocking(spi0, buffer_tx_W5500, buffer_rx_W5500, 4);
                    gpio_put(17, 1);

                    ind_buffer_tx_W5500 = 15;
                    }
        }
    return 0;
}
